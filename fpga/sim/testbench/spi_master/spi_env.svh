class spi_env #(
    parameter int DATA_WIDTH = 8,
    parameter int CPOL       = 0,
    parameter int CPHA       = 0
);
    virtual spi_if #(DATA_WIDTH) vif;

    mailbox #(spi_txn #(DATA_WIDTH)) gen2drv;
    mailbox #(spi_txn #(DATA_WIDTH)) gen2scb;
    mailbox #(spi_txn #(DATA_WIDTH)) mon2scb;
    event drv_done;

    spi_gen #(DATA_WIDTH)             gen;
    spi_drv #(DATA_WIDTH, CPOL, CPHA) drv;
    spi_mon #(DATA_WIDTH, CPOL, CPHA) mon;
    spi_scb #(DATA_WIDTH)             scb;

    function new(virtual spi_if #(DATA_WIDTH) vif, int num_txns = 10);
        this.vif = vif;
        gen2drv  = new();
        gen2scb  = new();
        mon2scb  = new();

        gen = new(gen2drv, gen2scb, drv_done, num_txns);
        drv = new(vif, gen2drv, drv_done);
        mon = new(vif, mon2scb);
        scb = new(gen2scb, mon2scb);
    endfunction

    task run();
        drv.reset();
        fork
            gen.run();
            drv.run();
            mon.run();
            scb.run();
        join_any

        // Wait until scoreboard has processed all generated transactions
        wait ((scb.pass_cnt + scb.fail_cnt) == gen.num_txns);
        disable fork;
        scb.report();
    endtask
endclass
