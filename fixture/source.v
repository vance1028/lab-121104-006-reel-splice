`timescale 1ns/1ps
module bench_source(input wire clk_a, clk_b, system_clk, cold, reset_b, move_a, move_b,
    input wire reverse_a, reverse_b, input wire clip_cmd, printer_take, print_only,
    input wire [1:0] new_holder, input wire [7:0] physical_mark,
    output wire [5:0] gray_a, gray_b, output reg [2:0] generation_b,
    output reg [1:0] holder, output reg print_valid, output reg [7:0] stored_mark);
    reg [5:0] a,b;
    reg b_was_reset;
    assign gray_a=a^(a>>1);
    assign gray_b=b^(b>>1);
    always @(posedge clk_a or posedge cold) begin
        if(cold) a<=0;
        else if(move_a) a<=reverse_a ? a-1'b1 : a+1'b1;
    end
    always @(posedge clk_b or posedge cold) begin
        if(cold) begin b<=0; generation_b<=0; b_was_reset<=0; end
        else begin
            b_was_reset<=reset_b;
            if(reset_b) begin
                b<=0;
                if(!b_was_reset) generation_b<=generation_b+1'b1;
            end else if(move_b) b<=reverse_b ? b-1'b1 : b+1'b1;
        end
    end
    always @(posedge system_clk) begin
        if(cold) begin holder<=0; print_valid<=0; stored_mark<=0; end
        else begin
            if(printer_take) print_valid<=0;
            if(clip_cmd && (!print_valid || printer_take)) begin
                holder<=new_holder; stored_mark<=physical_mark; print_valid<=1;
            end else if(print_only && (!print_valid || printer_take)) begin
                stored_mark<=physical_mark; print_valid<=1;
            end
        end
    end
endmodule
