#ifndef RCCAR_H
#define RCCAR_H
const uint8_t STATUS_OK  = 128;
const uint8_t RF_CHANNEL = 100;
uint8_t RF_NET_ADDR[] = { 19, 87, 5, 20, 2 };

const RH_NRF24::DataRate  RF_DATA_RATE = RH_NRF24::DataRate2Mbps;
const RH_NRF24::TransmitPower  RF_POWER = RH_NRF24::TransmitPower0dBm;

const uint8_t MSG_LENGTH = 5;

// This is an arduino hack to reboot the arduino.
// It is a pointer to a function, and the value of that pointer is 0
// Normally the value of a function pointer would be the address of a function.
// When a function is called, execution is transferred to the address of the function
// Since this function pointer has a value of 0, execution is transfered to address 0x0
// when it is called.  This has the effect of restarting the arduino from the bootloader.
void(* resetFunc) (void) = 0;
#endif
