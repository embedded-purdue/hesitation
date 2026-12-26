`timescale 1ns/1ps

import spi_tb_pkg::*;

module spi_master_tb;
    localparam int CLK_DIV    = 4;
    localparam int DATA_WIDTH = 8;
    localparam int CPOL       = 0;
    localparam int CPHA       = 0;

    logic clk = 1'b0;
    always #5 clk = ~clk;

    spi_if #(DATA_WIDTH) vif (.clk(clk));

    spi_master #(
        .CLK_DIV    (CLK_DIV),
        .DATA_WIDTH (DATA_WIDTH),
        .CPOL       (CPOL),
        .CPHA       (CPHA)
    ) dut (
        .clk      (clk),
        .n_rst    (vif.n_rst),
        .start    (vif.start),
        .tx_valid (vif.tx_valid),
        .tx_data  (vif.tx_data),
        .cs_req   (vif.cs_req),
        .busy     (vif.busy),
        .done     (vif.done),
        .rx_data  (vif.rx_data),
        .sclk     (vif.sclk),
        .mosi     (vif.mosi),
        .miso     (vif.miso),
        .cs_n     (vif.cs_n)
    );

    initial begin
        spi_test #(DATA_WIDTH, CPOL, CPHA) test;
        test = new(vif, 20);
        test.run();
        $finish;
    end
endmodule
