module adc #(
    parameter PWM_SYNC_ENABLE = 0
)(
    input clk_50m,
    input rst_n,
    output adc_clk,
    output adc_oe_n,
    output adc_stby_n,
    input adc_otr_in,
    input [9:0] adc_data_in,
    input pwm_sample_tick,
    output [11:0] theta_out,
    output reg sample_valid,
    output reg [9:0] last_raw,
    output reg [9:0] raw_min,
    output reg [9:0] raw_max,
    output reg [4:0] overrange_count
);
    reg [2:0] clock_count;
    // Keep the generated clock separate from counter bits used as data.
    reg adc_clock /* synthesis syn_preserve = 1 */;
    reg [2:0] startup_cycles;
    reg [9:0] adc_sample;
    reg adc_otr_sample;
    reg sample_ready;
    reg [17:0] frame_count;
    reg [13:0] sample_count;
    reg [15:0] sample_sum;
    reg [11:0] average;
    reg [9:0] window_last, window_min, window_max;
    reg [4:0] window_overrange;

    assign adc_clk = adc_clock; // 6.25 MHz, 80 ns high and low.
    assign adc_oe_n = 1'b0;
    assign adc_stby_n = 1'b0;
    assign theta_out = average;

    // The ADC updates after its rising edge. Capture the entire bus 80 ns later.
    // tOD is 25 ns typical, not a specified maximum; external timing still needs validation.
    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            clock_count <= 0;
            adc_clock <= 0;
            startup_cycles <= 0;
            adc_sample <= 0;
            adc_otr_sample <= 0;
            sample_ready <= 0;
        end else begin
            clock_count <= clock_count + 1'b1;
            adc_clock <= (clock_count >= 3'd3 && clock_count < 3'd7);
            if (clock_count == 3'd7) begin
                if (startup_cycles < 3'd4)
                    startup_cycles <= startup_cycles + 1'b1;
                else begin
                    adc_sample <= adc_data_in;
                    adc_otr_sample <= adc_otr_in;
                    sample_ready <= 1'b1;
                end
            end
        end
    end

    generate if (PWM_SYNC_ENABLE == 0) begin : fixed_sample_window
    // Preserve the 3 ms window and exactly 16 samples at 187.5 us intervals.
    always @(posedge clk_50m or negedge rst_n) begin
        if (!rst_n) begin
            frame_count <= 0;
            sample_count <= 0;
            sample_sum <= 0;
            average <= 0;
            sample_valid <= 0;
            last_raw <= 0;
            raw_min <= 0;
            raw_max <= 0;
            overrange_count <= 0;
            window_last <= 0;
            window_min <= 10'd1023;
            window_max <= 0;
            window_overrange <= 0;
        end else begin
            sample_valid <= 0;
            if (frame_count == 18'd149999)
                frame_count <= 0;
            else
                frame_count <= frame_count + 1'b1;
            if (sample_count == 14'd9374)
                sample_count <= 0;
            else
                sample_count <= sample_count + 1'b1;

            if (sample_count == 14'd9373 && sample_ready) begin
                sample_sum <= sample_sum + {adc_sample, 2'b00};
                window_last <= adc_sample;
                if (adc_sample < window_min) window_min <= adc_sample;
                if (adc_sample > window_max) window_max <= adc_sample;
                window_overrange <= window_overrange + {4'd0, adc_otr_sample};
            end else if (frame_count == 18'd149999) begin
                average <= sample_sum[15:4];
                sample_sum <= 0;
                last_raw <= window_last;
                raw_min <= window_min;
                raw_max <= window_max;
                overrange_count <= window_overrange;
                window_last <= 0;
                window_min <= 10'd1023;
                window_max <= 0;
                window_overrange <= 0;
                sample_valid <= 1;
            end
        end
    end
    end else begin : pwm_sample_window
        reg [9:0] raw_ring [0:15];
        reg otr_ring [0:15];
        reg [9:0] raw_snapshot [0:15];
        reg [3:0] ring_index;
        reg [4:0] ring_fill, fresh_ticks;
        reg [13:0] rolling_sum, snapshot_sum;
        reg [4:0] rolling_overrange, snapshot_overrange;
        reg [9:0] latest_raw, snapshot_last;
        reg scan_active;
        reg [3:0] scan_index;
        reg [9:0] scan_min, scan_max;
        integer index;
        wire accept_tick = pwm_sample_tick && sample_ready;

        // Keep the most recent 16 carrier-midpoint readings. Snapshot at 3 ms,
        // then scan min/max over 16 clocks; output cadence stays exactly 3 ms
        // with a constant 320 ns publication offset. Mean sample age is about
        // 0.81..0.92 ms rather than the legacy 1.406 ms sampling-window age.
        always @(posedge clk_50m or negedge rst_n) begin
            if (!rst_n) begin
                frame_count <= 0;
                average <= 0;
                sample_valid <= 0;
                last_raw <= 0;
                raw_min <= 0;
                raw_max <= 0;
                overrange_count <= 0;
                ring_index <= 0;
                ring_fill <= 0;
                fresh_ticks <= 0;
                rolling_sum <= 0;
                rolling_overrange <= 0;
                latest_raw <= 0;
                snapshot_sum <= 0;
                snapshot_last <= 0;
                snapshot_overrange <= 0;
                scan_active <= 0;
                scan_index <= 0;
                scan_min <= 1023;
                scan_max <= 0;
                for (index = 0; index < 16; index = index + 1) begin
                    raw_ring[index] <= 0;
                    otr_ring[index] <= 0;
                    raw_snapshot[index] <= 0;
                end
            end else begin
                sample_valid <= 0;
                if (accept_tick) begin
                    rolling_sum <= rolling_sum - {4'd0, raw_ring[ring_index]} + {4'd0, adc_sample};
                    rolling_overrange <= rolling_overrange - {4'd0, otr_ring[ring_index]} + {4'd0, adc_otr_sample};
                    raw_ring[ring_index] <= adc_sample;
                    otr_ring[ring_index] <= adc_otr_sample;
                    ring_index <= ring_index + 1'b1;
                    latest_raw <= adc_sample;
                    if (ring_fill < 16) ring_fill <= ring_fill + 1'b1;
                end
                if (frame_count == 18'd149999) begin
                    frame_count <= 0;
                    // A coincident tick belongs to the next frame; snapshot
                    // sum, diagnostics and raw words all use pre-edge state.
                    fresh_ticks <= accept_tick ? 5'd1 : 5'd0;
                    if (ring_fill == 16 && fresh_ticks == 16) begin
                        for (index = 0; index < 16; index = index + 1)
                            raw_snapshot[index] <= raw_ring[index];
                        snapshot_sum <= rolling_sum;
                        snapshot_overrange <= rolling_overrange;
                        snapshot_last <= latest_raw;
                        scan_active <= 1;
                        scan_index <= 0;
                        scan_min <= 1023;
                        scan_max <= 0;
                    end
                end else begin
                    frame_count <= frame_count + 1'b1;
                    if (accept_tick && fresh_ticks < 16) fresh_ticks <= fresh_ticks + 1'b1;
                end
                if (scan_active) begin
                    if (raw_snapshot[scan_index] < scan_min) scan_min <= raw_snapshot[scan_index];
                    if (raw_snapshot[scan_index] > scan_max) scan_max <= raw_snapshot[scan_index];
                    if (scan_index == 15) begin
                        average <= snapshot_sum[13:2];
                        last_raw <= snapshot_last;
                        raw_min <= raw_snapshot[15] < scan_min ? raw_snapshot[15] : scan_min;
                        raw_max <= raw_snapshot[15] > scan_max ? raw_snapshot[15] : scan_max;
                        overrange_count <= snapshot_overrange;
                        sample_valid <= 1;
                        scan_active <= 0;
                    end else scan_index <= scan_index + 1'b1;
                end
            end
        end
    end endgenerate
endmodule

