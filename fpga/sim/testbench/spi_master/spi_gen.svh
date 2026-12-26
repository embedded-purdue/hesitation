class spi_gen #(parameter int DATA_WIDTH = 8);
    mailbox #(spi_txn #(DATA_WIDTH)) gen2drv;
    mailbox #(spi_txn #(DATA_WIDTH)) gen2scb;
    event drv_done;
    int   num_txns;

    function new(mailbox #(spi_txn #(DATA_WIDTH)) gen2drv,
                 mailbox #(spi_txn #(DATA_WIDTH)) gen2scb,
                 event drv_done,
                 int num_txns = 10);
        this.gen2drv  = gen2drv;
        this.gen2scb  = gen2scb;
        this.drv_done = drv_done;
        this.num_txns = num_txns;
    endfunction

    task run();
        repeat (num_txns) begin
            spi_txn #(DATA_WIDTH) t = new();
            if (!t.randomize())
                $fatal(1, "[GEN] Randomization failed");
            gen2drv.put(t.copy());
            gen2scb.put(t.copy());
            @(drv_done); // Handshake: wait until driver finishes this frame
        end
    endtask
endclass
