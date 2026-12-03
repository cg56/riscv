`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
//
// Memory mapped I/O to write to the 16 leds.
//
// Copyright Colm Gavin, 2026. All rights reserved.
// 
//////////////////////////////////////////////////////////////////////////////////

module leds(
    output [7:0] leds,
    input clock,            // 100Mhz clock
    inout[31:0] data_io,    // Only supports writing
    input enable,           // Enable the memory mapped I/O
    input write,            // Request to write
    output reg complete     // The write request is complete
    );
    
    reg[7:0] led_reg;
    assign leds = led_reg;
    
    // Read the values of the switches
    
    always @(posedge clock) begin
        if (write & enable) begin
            led_reg <= data_io[7:0];
            complete <= 1;
        end else
            complete <= 0;
    end
endmodule
