class spi_drv #(
    parameter int DATA_WIDTH = 8,
    parameter int CPOL       = 0,
    parameter int CPHA       = 0
);
    virtual spi_if #(DATA_WIDTH) vif;
    mailbox #(spi_txn #(DATA_WIDTH)) gen2drv;
    event drv_done;

    function new(virtual spi_if #(DATA_WIDTH) vif,
                 mailbox #(spi_txn #(DATA_WIDTH)) gen2drv,
                 event drv_done);
        this.vif      = vif;
        this.gen2drv  = gen2drv;
        this.drv_done = drv_done;
    endfunction

    task reset();
        vif.cb_drv.n_rst    <= 1'b0;
        vif.cb_drv.start    <= 1'b0;
        vif.cb_drv.tx_valid <= 1'b0;
        vif.cb_drv.tx_data  <= '0;
        vif.cb_drv.cs_req   <= 1'b0;
        vif.cb_drv.miso     <= 1'b0;
        repeat (5) @(vif.cb_drv);
        vif.cb_drv.n_rst    <= 1'b1;
        repeat (2) @(vif.cb_drv);
    endtask

    // Drives MISO bits in parallel with the transfer
    task automatic drive_slave_miso(logic [DATA_WIDTH-1:0] data);
        int bit_idx = DATA_WIDTH - 1;

        // CPHA == 0: MSB must be on MISO before the first leading edge
        if (CPHA == 0) begin
            vif.miso = data[bit_idx];
            bit_idx--;
        end

        while (bit_idx >= 0) begin
            // Wait for the shifting edge (opposite of sampling edge)
            if (CPOL == 0) begin
                if (CPHA == 0) @(negedge vif.sclk);
                else           @(posedge vif.sclk);
            end else begin
                if (CPHA == 0) @(posedge vif.sclk);
                else           @(negedge vif.sclk);
            end
            vif.miso = data[bit_idx];
            bit_idx--;
        end
    endtask


    task run();
        forever begin
            spi_txn #(DATA_WIDTH) t;
            gen2drv.get(t);

            // Launch transaction
            vif.cb_drv.cs_req   <= 1'b1;
            vif.cb_drv.start    <= 1'b1;
            vif.cb_drv.tx_valid <= 1'b1;
            vif.cb_drv.tx_data  <= t.tx_data;

            fork
                drive_slave_miso(t.miso_data);
                begin
                    @(vif.cb_drv);
                    vif.cb_drv.start    <= 1'b0;
                    vif.cb_drv.tx_valid <= 1'b0;
                    // Wait for transfer to complete
                    do @(vif.cb_drv); while (!vif.cb_drv.done);
                    vif.cb_drv.cs_req <= t.hold_cs;
                end
            join

            ->drv_done;
        end
    endtask
endclass
