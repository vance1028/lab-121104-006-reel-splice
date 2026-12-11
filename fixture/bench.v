`timescale 1ns/1ps
module bench;
    reg sys=0, aclk=0, bclk=0, cold=1;
    always #10 sys=~sys;
    always #41.667 aclk=~aclk;
    always #25 bclk=~bclk;
    reg [23:0] row=0;
    wire [5:0] a,b;
    wire [2:0] gen;
    wire [1:0] clip;
    wire print_valid;
    wire [7:0] mark;
    reg [1023:0] vectors,wave;
    integer fd,status,cycle;
    bench_source source(aclk,bclk,sys,cold,row[23],row[22],row[21],row[20],row[19],
                        row[18],row[17],row[14],row[16:15],row[7:0],a,b,gen,clip,print_valid,mark);
    initial begin
        if (!$value$plusargs("vectors=%s", vectors) || !$value$plusargs("wave=%s",wave)) $finish_and_return(2);
        fd=$fopen(vectors,"r");
        if (fd==0) $finish_and_return(2);
        $dumpfile(wave);
        $dumpvars(0,bench);
        repeat (6) @(negedge sys);
        cold=0; cycle=0;
        status=$fscanf(fd,"%h",row);
        while(status==1) begin
            @(posedge sys); #1;
            $display("t=%0d gray_a=%h gray_b=%h epoch_b=%d clip=%d print_valid=%b mark=%02h",
                     cycle,a,b,gen,clip,print_valid,mark);
            cycle=cycle+1;
            @(negedge sys);
            status=$fscanf(fd,"%h",row);
        end
        if (!$feof(fd) || cycle<5) $finish_and_return(3);
        $fclose(fd);
        $finish;
    end
endmodule
