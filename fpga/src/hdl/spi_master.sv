module spi_master #(
    parameter CLK_DIV = 4,
    parameter DATA_WIDTH = 8,
    parameter CPOL = 0,
    parameter CPHA = 0
) (
    input logic clk,
    input logic n_rst,
    input logic start,
    input logic tx_valid,
    input logic [DATA_WIDTH-1:0] tx_data,
    input logic cs_req,
    output logic busy,
    output logic done,
    output logic [DATA_WIDTH-1:0] rx_data,
    output logic sclk,
    output logic mosi,
    input logic miso,
    output logic cs_n
);

    localparam TOTAL_EDGES = DATA_WIDTH * 2;

    typedef enum logic [1:0] {
        IDLE,
        TRANSFER,
        CS_HOLD
    } state_t;

    state_t state, next_state;

    logic [$clog2(CLK_DIV)-1:0] clk_cnt;
    logic [$clog2(TOTAL_EDGES):0] edge_cnt;
    logic [DATA_WIDTH-1:0] tx_shift;
    logic [DATA_WIDTH-1:0] rx_shift;
    logic sclk_int;

    logic sclk_tick;
    logic transfer_done;
    logic start_transfer;
    logic is_rising_edge;
    logic is_falling_edge;
    logic sample_en;
    logic shift_en;

    assign start_transfer = start && tx_valid;
    assign sclk_tick = (state == TRANSFER) && (clk_cnt == CLK_DIV - 1);
    assign transfer_done = sclk_tick && (edge_cnt == TOTAL_EDGES - 1);
    assign is_rising_edge = (edge_cnt[0] == 1'b0);
    assign is_falling_edge = (edge_cnt[0] == 1'b1);
    assign sample_en = (CPHA == 1'b0) ? is_rising_edge : is_falling_edge;
    assign shift_en = (CPHA == 1'b0) ? is_falling_edge : is_rising_edge;

    assign sclk = sclk_int;
    assign cs_n = (state == IDLE);
    assign busy = (state == TRANSFER);
    assign rx_data = rx_shift;

    always_ff @(posedge clk, negedge n_rst) begin : STATE_REGISTER
        if (!n_rst) begin
            state <= IDLE;
        end else begin
            state <= next_state;
        end
    end : STATE_REGISTER

    always_comb begin : NEXT_STATE_LOGIC
        next_state = state;

        case (state)
            IDLE: begin
                if (cs_req) begin
                    next_state = tx_valid ? TRANSFER : CS_HOLD;
                end
            end

            CS_HOLD: begin
                if (!cs_req) begin
                    next_state = IDLE;
                end else if (tx_valid) begin
                    next_state = TRANSFER;
                end
            end

            TRANSFER: begin
                if (transfer_done) begin
                    next_state = cs_req ? CS_HOLD : IDLE;
                end
            end

            default: next_state = IDLE;
        endcase
    end : NEXT_STATE_LOGIC

    always_ff @(posedge clk or negedge n_rst) begin
        if (!n_rst) begin
            clk_cnt <= '0;
            edge_cnt <= '0;
            tx_shift <= '0;
            rx_shift <= '0;
            sclk_int <= 1'b0;
            mosi <= 1'b0;
            done <= 1'b0;
        end else begin
            done <= 1'b0;

            case (state)
                IDLE, CS_HOLD: begin
                    sclk_int <= CPOL;
                    clk_cnt <= '0;
                    edge_cnt <= '0;

                    if (cs_req && tx_valid) begin
                        tx_shift <= tx_data;
                        if (!CPHA) begin
                            mosi <= tx_data[DATA_WIDTH-1];
                            tx_shift <= {tx_data[DATA_WIDTH-2:0], 1'b0};
                        end
                    end
                end

                TRANSFER: begin
                    if (!sclk_tick) begin
                        clk_cnt <= clk_cnt + 1'b1;
                    end else begin
                        clk_cnt <= '0;
                        sclk_int <= ~sclk_int;

                        if (sample_en) begin
                            rx_shift <= {rx_shift[DATA_WIDTH-2:0], miso};
                        end

                        if (shift_en && !transfer_done) begin
                            mosi <= tx_shift[DATA_WIDTH-1];
                            tx_shift <= {tx_shift[DATA_WIDTH-2:0], 1'b0};
                        end

                        if (transfer_done) begin
                            edge_cnt <= '0;
                            done <= 1'b1;
                        end else begin
                            edge_cnt <= edge_cnt + 1'b1;
                        end
                    end
                end

                default: begin
                    clk_cnt  <= '0;
                    edge_cnt <= '0;
                    sclk_int <= CPOL;
                end
            endcase
        end
    end

endmodule
