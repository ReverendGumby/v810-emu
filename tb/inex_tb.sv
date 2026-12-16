// Interrupt development testbench
//
// Copyright (c) 2025 David Hunter
//
// This program is GPL licensed. See COPYING for the full license.

`timescale 1us / 1ns

module inex_tb();

bit             clk, ce, res;
bit             halted;

wire [31:0]     cpu_a;
logic [31:0]    cpu_d_i;
wire [31:0]     cpu_d_o;
wire [3:0]      cpu_ben;
wire [1:0]      cpu_st;
wire            cpu_dan;
wire            cpu_mrqn;
wire            cpu_rw;
wire            cpu_bcystn;
wor             cpu_readyn;
wand            cpu_szrqn;

logic           cpu_int;
logic [3:0]     cpu_intv;
logic           cpu_nmi;

int             imem_ws, imem_dw;
logic           imem_cen;
logic [31:0]    imem_do, idbr_ctlr_di;

int             dmem_ws, dmem_dw;
logic           dmem_cen;
logic [31:0]    dmem_di, dmem_do, ddbr_ctlr_di;

logic           unk_cen;

initial begin
    $timeformat(-9, 0, " ns", 1);

    $dumpfile("inex_tb.vcd");
    $dumpvars();
end

v810 dut
  (
   .RESn(~res),
   .CLK(clk),
   .CE(ce),

   .A(cpu_a),
   .D_I(cpu_d_i),
   .D_O(cpu_d_o),
   .BEn(cpu_ben),
   .ST(cpu_st),
   .DAn(cpu_dan),
   .MRQn(cpu_mrqn),
   .RW(cpu_rw),
   .BCYSTn(cpu_bcystn),
   .READYn(cpu_readyn),
   .SZRQn(cpu_szrqn),

   .INT(cpu_int),
   .INTVn(~cpu_intv),
   .NMIn(~cpu_nmi)
   );

always @* begin
    if (~imem_cen)
        cpu_d_i = idbr_ctlr_di;
    else if (~dmem_cen)
        cpu_d_i = ddbr_ctlr_di;
    else
        cpu_d_i = '0;
end

//assign cpu_readyn = unk_cen & imem_cen & dmem_cen;
assign cpu_readyn = '0;
assign cpu_szrqn = '1;

data_bus_resizer idbr
  (
   .WS(imem_ws),
   .DW(imem_dw),
   .CLK(clk),
   .CE(ce),
   .CTLR_A1(cpu_a[1]),
   .CTLR_DAn(cpu_dan),
   .CTLR_BEn(cpu_ben),
   .CTLR_READYn(cpu_readyn),
   .CTLR_SZRQn(cpu_szrqn),
   .CTLR_DI(idbr_ctlr_di),
   .CTLR_DO(),
   .MEM_nCE('0),
   .MEM_DI(),
   .MEM_DO(imem_do)
   );

assign imem_ws = dmem_ws;
assign imem_dw = dmem_dw;

ram #(10, 32) imem
  (
   .CLK(clk),
   .nCE(imem_cen),
   .nWE('1),
   .nOE('0),
   .nBE(cpu_ben),
   .A(cpu_a[11:2]),
   .DI('Z),
   .DO(imem_do)
   );

data_bus_resizer ddbr
  (
   .WS(dmem_ws),
   .DW(dmem_dw),
   .CLK(clk),
   .CE(ce),
   .CTLR_A1(cpu_a[1]),
   .CTLR_DAn(cpu_dan),
   .CTLR_BEn(cpu_ben),
   .CTLR_READYn(cpu_readyn),
   .CTLR_SZRQn(cpu_szrqn),
   .CTLR_DI(ddbr_ctlr_di),
   .CTLR_DO(cpu_d_o),
   .MEM_nCE('0),
   .MEM_DI(dmem_di),
   .MEM_DO(dmem_do)
   );

ram #(10, 32) dmem
  (
   .CLK(clk),
   .nCE(dmem_cen),
   .nWE(cpu_rw),
   .nOE(~cpu_rw),
   .nBE(cpu_ben),
   .A(cpu_a[11:2]),
   .DI(dmem_di),
   .DO(dmem_do)
   );

assign dmem_cen = ~(~cpu_mrqn & ~cpu_a[31]);
assign imem_cen = ~(~cpu_mrqn & cpu_a[31]);
assign unk_cen = ~(dmem_cen & imem_cen);

initial begin
    halted = 0;
    res = 1;
    ce = 0;
    cpu_int = 0;
    cpu_intv = 0;
    cpu_nmi = 0;
    clk = 1;
end

always begin :ckgen
    #0.01 clk = ~clk; // 50 MHz
end

always @(posedge clk)
    ce <= ~ce;

//////////////////////////////////////////////////////////////////////

bit pc_resvec = '0;
int pc_resvec_cnt = 0;

always @(dut.eu.pc) begin
    if (pc_resvec ^ (dut.eu.pc == 32'hfffffff0)) begin
        pc_resvec ^= '1;
        if (pc_resvec)
            pc_resvec_cnt ++;
    end
end

event test_started;

task start_test;
    -> test_started;

    repeat (10) @(posedge clk) ;
    while (ce) @(posedge clk) ;
    res <= 0;
    cpu_nmi <= 0;
    cpu_int <= 0;
    cpu_intv <= 0;
    //repeat (11) @(posedge clk) ; // wait for IF fetching first ins.
    repeat (2) @(posedge clk) ; // wait for reset interrupt latched
    while (ce) @(posedge clk) ;

    pc_resvec_cnt = 0;
endtask

task end_test;
    if (!halted)
        @(posedge halted) ;     // wait for HALT instruction

    disable emergency_exit;

    assert(pc_resvec_cnt == 1) else $fatal(1, "Reset vector re-entered");

    repeat (20) @(posedge clk) ;
    while (ce) @(posedge clk) ;
    res <= 1;
endtask


//////////////////////////////////////////////////////////////////////

task test_nmi;
    imem.load_hex16("inex_imem_nmi.hex");

    for (int i = 0; i < 30; i++) begin
        //$display("%t: NMI at RESET + %1dcy", $realtime, i);
        start_test;

        repeat (i) @(posedge clk) ;
        //while (ce) @(posedge clk) ;
        cpu_nmi <= '1;
        repeat (2) @(posedge clk) ;
        cpu_nmi <= '0;

        end_test;

        assert(dut.eu.rf.rmem[1] == 32'h5);
        assert(dut.sr.psw == 32'h00009000);
        assert(dut.sr.eipsw == 32'h00000000);
        assert(dut.sr.eipc == 32'h8000000c);
        assert(dut.sr.ecr.fecc == 16'hffd0);
        assert(dut.sr.ecr.eicc == 16'hfff0);
    end
endtask

task test_int8;
    imem.load_hex16("inex_imem_int8.hex");

    for (int i = 50; i < 200; i++) begin
    bit pc_loop;
    int pc_loop_cnt;
        $display("%t: INT8 at RESET + %1dcy", $realtime, i);
        start_test;

        pc_loop = '0;
        pc_loop_cnt = 0;
        repeat (i) begin
            @(posedge clk) ;
            if (pc_loop ^ (dut.eu.pc == 32'h80000008)) begin
                pc_loop ^= '1;
                if (pc_loop)
                    pc_loop_cnt += 1;
            end
        end
        //while (ce) @(posedge clk) ;
        cpu_int <= '1;
        cpu_intv <= 4'd8;

        end_test;

        assert(dut.sr.psw == 32'h00095000);
        assert(dut.sr.eipsw == 32'h00080000);
        assert(dut.sr.eipc == 32'h80000008);
        assert(dut.sr.ecr.fecc == '0);
        assert(dut.sr.ecr.eicc == 16'hfe80);

        if (pc_loop_cnt == 3)
            i = 10000;
    end
endtask

task test_int7_dis;
    imem.load_hex16("inex_imem_int7_dis.hex");

    for (int i = 0; i < 30; i++) begin
        //$display("%t: INT7 (disabled) at RESET + %1dcy", $realtime, i);
        start_test;

        repeat (i) @(posedge clk) ;
        //while (ce) @(posedge clk) ;
        cpu_int <= '1;
        cpu_intv <= 4'd7;

        end_test;

        assert(dut.sr.psw == 32'h00080000);
        assert(dut.sr.eipsw == '0);
        assert(dut.sr.ecr.eicc == 16'hfff0);
    end
endtask

task test_ldsr_int8;
    imem.load_hex16("inex_imem_ldsr_int8.hex");

    // Test a race between (1) start of INT interrupt execution and
    // (2) an LDSR PSW, {ID=1} instruction disables interrupts.

    $display("%t: LDSR PSW with INT8 pending", $realtime);
    start_test;

    cpu_int <= '1;
    cpu_intv <= 4'd8;

    end_test;

    // The expected outcome: The interrupt is taken normally (e.g, no
    // false double exception), the EIPSW (saved PSW) has ID=1, and
    // the EIPC points to the instruction after LDSR.

    assert(dut.sr.psw == 32'h00095000);
    assert(dut.sr.eipsw == 32'h00081000);
    assert(dut.sr.eipc == 32'h8000000e);
    assert(dut.sr.ecr.fecc == '0);
    assert(dut.sr.ecr.eicc == 16'hfe80);
    assert(dut.sr.fepc == '0);
    assert(dut.sr.fepsw == '0);
endtask

task test_reti_int8;
    imem.load_hex16("inex_imem_reti_int8.hex");

    // Enable interrupts with RETI, then immediately execute an LDSR
    // PSW, {ID=1} instruction that disables interrupts.

    $display("%t: RETI enables interrupts, LDSR PSW sets ID=1", $realtime);
    start_test;

    cpu_int <= '1;
    cpu_intv <= 4'd8;

    end_test;

    // The expected outcome: The interrupt is taken normally (e.g, no
    // false double exception), the EIPSW (saved PSW) has ID=0, and
    // the EIPC points to the LDSR.

    assert(dut.sr.psw == 32'h00095000);
    assert(dut.sr.eipsw == 32'h00080000);
    assert(dut.sr.eipc == 32'h8000001e);
    assert(dut.sr.ecr.fecc == '0);
    assert(dut.sr.ecr.eicc == 16'hfe80);
    assert(dut.sr.fepc == '0);
    assert(dut.sr.fepsw == '0);
endtask

task test_int8_int9;
    imem.load_hex16("inex_imem_int8_int9.hex");

    $display("%t: INT9 during INT8", $realtime);
    start_test;

    cpu_int <= '1;
    cpu_intv <= 4'd8;

    while (dut.sr.psw.i != 4'h9)
        @(posedge clk) ;

    assert(dut.sr.psw == 32'h00095000);
    assert(dut.sr.eipsw == 32'h00080000);
    assert(dut.sr.eipc == 32'h80000008);
    assert(dut.sr.ecr.fecc == '0);
    assert(dut.sr.ecr.eicc == 16'hfe80);

    cpu_intv <= 4'd9;

    end_test;

    assert(dut.sr.psw == 32'h000A5002);
    assert(dut.sr.eipsw == 32'h00090002);
    assert(dut.sr.eipc == 32'h8000001A);
    assert(dut.sr.ecr.fecc == '0);
    assert(dut.sr.ecr.eicc == 16'hfe90);
endtask

task test_all;
    test_nmi;
    test_int8;
    test_int7_dis;
    test_ldsr_int8;
    test_reti_int8;
    test_int8_int9;
endtask

task test_all_ram_modes;
    $display("%t: RAM: Bypass T1 state, 32-bit, 0-wait", $realtime);
    dut.mem.dbg_bypass_ebi_t1 = '1;
    dmem_ws = 0;
    dmem_dw = 32;
    test_all;
    dut.mem.dbg_bypass_ebi_t1 = '0;

    $display("%t: RAM: 32-bit, 0-wait", $realtime);
    dmem_ws = 0;
    dmem_dw = 32;
    test_all;

    $display("%t: RAM: 32-bit, 1-wait", $realtime);
    dmem_ws = 1;
    dmem_dw = 32;
    test_all;

    $display("%t: RAM: 16-bit, 0-wait", $realtime);
    dmem_ws = 0;
    dmem_dw = 16;
    test_all;

    $display("%t: RAM: 16-bit, 1-wait", $realtime);
    dmem_ws = 1;
    dmem_dw = 16;
    test_all;
endtask

task test_all_modes;
    test_all_ram_modes;
endtask

initial #0 begin
    test_all_modes;

    $display("Done!");
    $finish();
end

always @test_started begin
    begin :emergency_exit
        #20 ;
        // If we reach this point, halted didn't assert in time.
        $error("Emergency exit!");
        $fatal(1);
    end
end

always @(posedge clk) if (ce) begin
    if (res)
        halted <= '0;
    else begin
        if (~cpu_dan & ~cpu_readyn & cpu_mrqn & cpu_st[0])
            halted <= '1;
    end
end

/* -----\/----- EXCLUDED -----\/-----
always @(posedge clk) if (ce) begin
    if (~(res | dut.eu.ex_stall | dut.eu.ex_flush | dut.eu.idex_exc | ~|dut.eu.idex_ctl.ex))
        $display("{EX} PC=%x IR=%x", dut.eu.idex_pc, dut.eu.idex_ir);
end
 -----/\----- EXCLUDED -----/\----- */

endmodule

//////////////////////////////////////////////////////////////////////

// Local Variables:
// compile-command: "iverilog -g2012 -grelative-include -s inex_tb -o inex_tb.vvp -f v810.files ram.sv data_bus_resizer.sv inex_tb.sv && ./inex_tb.vvp"
// End:
