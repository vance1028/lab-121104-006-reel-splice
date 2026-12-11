`timescale 1ns/1ps
module bench_source(
    input wire clk, input wire reset, input wire [6:0] drive,
    input wire [23:0] data,
    output wire [7:0] flags, output wire [15:0] reading
);

    reg [5:0] a,b;
    reg latch_side;
    reg [2:0] epoch;
    assign flags={epoch,latch_side,drive[3:0]};
    assign reading={2'b0,b,2'b0,a};
    always @(posedge clk) begin
        if(reset) begin a<=0; b<=0; latch_side<=0; epoch<=0; end
        else begin
            if(drive[0]) a<=drive[2] ? a-1'b1 : a+1'b1;
            if(drive[1]) b<=drive[2] ? b-1'b1 : b+1'b1;
            if(drive[3]) latch_side<=data[0];
            if(drive[4]) begin b<=0; epoch<=epoch+1'b1; end
        end
    end

endmodule
