class spi_mon #(
    parameter int DATA_WIDTH = 8,
    parameter int CPOL       = 0,
    parameter int CPHA       = 0
);
    virtual spi_if #(DATA_WIDTH) vif;
    mailbox #(spi_txn #(DATA_WIDTH)) mon2scb;

    function new(virtual spi_if #(DATA_WIDTH) vif,
                 mailbox #(spi_txn #(DATA_WIDTH)) mon2scb);
        this.vif     = vif;
        this.mon2scb = mon2scb;
    endfunction

        task run();
        forever begin
            spi_txn #(DATA_WIDTH) t = new();
            logic [DATA_WIDTH-1:0] mosi_shift = '0;

            @(posedge vif.busy);

            // Sample all DATA_WIDTH bits on the active SPI sampling edge
            for (int i = 0; i < DATA_WIDTH; i++) begin
                if (CPOL == 0) begin
                    if (CPHA == 0) @(posedge vif.sclk);
                    else           @(negedge vif.sclk);
                end else begin
                    if (CPHA == 0) @(negedge vif.sclk);
                    else           @(posedge vif.sclk);
                end
                mosi_shift = {mosi_shift[DATA_WIDTH-2:0], vif.mosi};
            end

            // Wait for done pulse so rx_data has finished updating
            @(posedge vif.done);
            @(posedge vif.clk);

            t.mosi_captured = mosi_shift;
            t.rx_data       = vif.rx_data;
            mon2scb.put(t);
        end
    endtask

endclass
