`timescale 1ns/1ps

interface spi_if #(
    parameter int DATA_WIDTH = 8
) (
    input logic clk
);
    logic                  n_rst;
    logic                  start;
    logic                  tx_valid;
    logic [DATA_WIDTH-1:0] tx_data;
    logic                  cs_req;
    logic                  busy;
    logic                  done;
    logic [DATA_WIDTH-1:0] rx_data;
    logic                  sclk;
    logic                  mosi;
    logic                  miso;
    logic                  cs_n;

    // Driver clocking block: drives inputs on posedge clk with skew
    clocking cb_drv @(posedge clk);
        default input #1step output #1;
        output n_rst, start, tx_valid, tx_data, cs_req, miso;
        input  busy, done, rx_data, sclk, mosi, cs_n;
    endclocking

    // Monitor clocking block: passively samples everything
    clocking cb_mon @(posedge clk);
        default input #1step;
        input n_rst, start, tx_valid, tx_data, cs_req;
        input busy, done, rx_data, sclk, mosi, miso, cs_n;
    endclocking

    modport DRV (clocking cb_drv, input clk);
    modport MON (clocking cb_mon, input clk);
endinterface
