class spi_test #(
    parameter int DATA_WIDTH = 8,
    parameter int CPOL       = 0,
    parameter int CPHA       = 0
);
    spi_env #(DATA_WIDTH, CPOL, CPHA) env;

    function new(virtual spi_if #(DATA_WIDTH) vif, int num_txns = 20);
        env = new(vif, num_txns);
    endfunction

    task run();
        env.run();
    endtask
endclass
