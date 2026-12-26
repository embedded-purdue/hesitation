class spi_scb #(parameter int DATA_WIDTH = 8);
    mailbox #(spi_txn #(DATA_WIDTH)) gen2scb;
    mailbox #(spi_txn #(DATA_WIDTH)) mon2scb;
    int pass_cnt = 0;
    int fail_cnt = 0;

    function new(mailbox #(spi_txn #(DATA_WIDTH)) gen2scb,
                 mailbox #(spi_txn #(DATA_WIDTH)) mon2scb);
        this.gen2scb = gen2scb;
        this.mon2scb = mon2scb;
    endfunction

    task run();
        forever begin
            spi_txn #(DATA_WIDTH) exp_t, act_t;
            gen2scb.get(exp_t);
            mon2scb.get(act_t);

            if ((act_t.mosi_captured === exp_t.tx_data) &&
                (act_t.rx_data       === exp_t.miso_data)) begin
                pass_cnt++;
                $display("[SCB][PASS] exp_mosi=0x%0h act_mosi=0x%0h | exp_rx=0x%0h act_rx=0x%0h",
                         exp_t.tx_data, act_t.mosi_captured, exp_t.miso_data, act_t.rx_data);
            end else begin
                fail_cnt++;
                $error("[SCB][FAIL] exp_mosi=0x%0h act_mosi=0x%0h | exp_rx=0x%0h act_rx=0x%0h",
                       exp_t.tx_data, act_t.mosi_captured, exp_t.miso_data, act_t.rx_data);
            end
        end
    endtask

    function void report();
        $display("=== SCOREBOARD SUMMARY: PASS=%0d FAIL=%0d ===", pass_cnt, fail_cnt);
    endfunction
endclass
