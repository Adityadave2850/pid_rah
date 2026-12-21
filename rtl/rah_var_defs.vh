`define TOTAL_APPS 1

// RAH app ID of the MPU-6050 PID app. Must match APP_ID in sw/pid_rah.c
`define PID_APP 1

`define VERSION "1.4.0"

`define GET_DATA_RAH(a) rd_data[a * RAH_PACKET_WIDTH +: RAH_PACKET_WIDTH]
`define SET_DATA_RAH(a) wr_data[a * RAH_PACKET_WIDTH +: RAH_PACKET_WIDTH]
