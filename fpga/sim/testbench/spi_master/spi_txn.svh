class spi_txn #(parameter int DATA_WIDTH = 8);
    // Stimulus fields
    rand logic [DATA_WIDTH-1:0] tx_data;
    rand logic [DATA_WIDTH-1:0] miso_data; // Simulated slave response byte
    rand bit                    hold_cs;   // Keep cs_req high after transfer?

    // Observed fields (filled by Monitor)
    logic [DATA_WIDTH-1:0] mosi_captured;
    logic [DATA_WIDTH-1:0] rx_data;

    function spi_txn #(DATA_WIDTH) copy();
        spi_txn #(DATA_WIDTH) c = new();
        c.tx_data       = this.tx_data;
        c.miso_data     = this.miso_data;
        c.hold_cs       = this.hold_cs;
        c.mosi_captured = this.mosi_captured;
        c.rx_data       = this.rx_data;
        return c;
    endfunction

    function void display(string tag = "TXN");
        $display("[%0t][%s] tx_data=0x%0h miso_data=0x%0h hold_cs=%0b | mosi=0x%0h rx_data=0x%0h",
                 $time, tag, tx_data, miso_data, hold_cs, mosi_captured, rx_data);
    endfunction
endclass
