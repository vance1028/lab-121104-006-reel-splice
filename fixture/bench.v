`timescale 1ns/1ps
module bench;
    reg clk=0;
    always #5 clk=~clk;
    reg [31:0] row;
    reg [1023:0] vectors,wave;
    wire [7:0] flags;
    wire [15:0] reading;
    integer fd,status,cycle;
    bench_source source(clk,row[31],row[30:24],row[23:0],flags,reading);
    initial begin
        if (!$value$plusargs("vectors=%s",vectors) || !$value$plusargs("wave=%s",wave)) $finish_and_return(2);
        fd=$fopen(vectors,"r");
        if (fd==0) $finish_and_return(2);
        $dumpfile(wave);
        $dumpvars(0,bench);
        cycle=0;
        status=$fscanf(fd,"%h",row);
        while(status==1) begin
            @(posedge clk); #1;
            $display("t=%0d fixture_flags=%02h reading=%04h",cycle,flags,reading);
            cycle=cycle+1;
            @(negedge clk);
            status=$fscanf(fd,"%h",row);
        end
        if (!$feof(fd) || cycle<5) $finish_and_return(3);
        $fclose(fd);
        $finish;
    end
endmodule
