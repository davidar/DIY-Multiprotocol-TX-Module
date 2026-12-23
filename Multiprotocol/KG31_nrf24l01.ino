/*
 This project is free software: you can redistribute it and/or modify
 it under the terms of the GNU General Public License as published by
 the Free Software Foundation, either version 3 of the License, or
 (at your option) any later version.

 Multiprotocol is distributed in the hope that it will be useful,
 but WITHOUT ANY WARRANTY; without even the implied warranty of
 MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 GNU General Public License for more details.

 You should have received a copy of the GNU General Public License
 along with Multiprotocol.  If not, see <http://www.gnu.org/licenses/>.
 */
// Compatible with the KG31 2.4GHz ceiling fan remote (Marckee PP-KG31-2.4G) of Claro and Crestar DC fans.
// Not an RC protocol: each switch movement sends one button press, like the remote does.

#if defined(KG31_NRF24L01_INO)

#include "iface_xn297.h"

#define KG31_PACKET_PERIOD		1510	// 9 identical packets per train...
#define KG31_TRAIN_PERIOD		29000	// ...5 trains per press, PID incremented between trains
#define KG31_PACKETS_PER_TRAIN	9
#define KG31_TRAINS_PER_PRESS	5
#define KG31_POLL_PERIOD		10000	// switch polling when idle
#define KG31_PAYLOAD_SIZE		7
#define KG31_PACKET_SIZE		16		// 5 address bytes, 10 bit PCF, 7 payload bytes, 16 bit CRC, 6 bit tail
#define KG31_HYSTERESIS			30		// speed channel, ~3.6%
#define KG31_SETTLE_POLLS		50		// 500ms after start up where the switch positions are only recorded

enum {
	KG31_ONOFF = 0,
	KG31_LIGHT_ON,		// also steps the colour temperature
	KG31_LIGHT_OFF,
	KG31_DIM_UP,
	KG31_DIM_DOWN,
	KG31_WIND,			// "windy" / natural breeze mode
	KG31_SPEED1,		// SPEED1..SPEED6 must stay in order
	KG31_SPEED2,
	KG31_SPEED3,
	KG31_SPEED4,
	KG31_SPEED5,
	KG31_SPEED6,
	KG31_TIMER2H,		// TIMER2H..TIMER6H must stay in order
	KG31_TIMER4H,
	KG31_TIMER6H,
	KG31_NO_KEY = 0xFF
};

// Key codes: low nibble of payload byte 2, payload bytes 3 and 4
const uint8_t PROGMEM KG31_keys[][3] = {
	{ 0x00, 0x00, 0x0F },	// On/Off
	{ 0x00, 0x00, 0xCF },	// Light on
	{ 0x03, 0x00, 0x30 },	// Light off
	{ 0x00, 0xC0, 0xC0 },	// Dim up
	{ 0x03, 0x00, 0xC0 },	// Dim down
	{ 0x00, 0x00, 0xCC },	// Wind
	{ 0x00, 0x00, 0x03 },	// Speed 1
	{ 0x00, 0x00, 0x0C },	// Speed 2
	{ 0x00, 0x00, 0x30 },	// Speed 3
	{ 0x00, 0x00, 0xC0 },	// Speed 4
	{ 0x00, 0x03, 0x00 },	// Speed 5
	{ 0x00, 0x0C, 0x00 },	// Speed 6
	{ 0x00, 0x30, 0x0C },	// Timer 2h
	{ 0x03, 0x00, 0x0C },	// Timer 4h
	{ 0x00, 0x00, 0xF0 },	// Timer 6h
};

// Inputs: CH5 On/Off, CH6 Light, CH7 Dim, CH8 Wind, CH9 Speed, CH10 Timer
#define KG31_NUM_INPUTS	6
static uint8_t KG31_state[KG31_NUM_INPUTS];		// last acted on
static uint8_t KG31_last[KG31_NUM_INPUTS];		// last poll, for debouncing
static uint8_t KG31_pid;
static uint8_t KG31_settle;

// 3 position switch: 0=middle, 1=low, 2=high
static uint8_t __attribute__((unused)) KG31_3pos(uint8_t ch)
{
	if(Channel_data[ch] < CHANNEL_MIN_COMMAND)
		return 1;
	if(Channel_data[ch] > CHANNEL_MAX_COMMAND)
		return 2;
	return 0;
}

// Speed channel: 6 equal zones from -100% to +100%, a 6 position switch lands in the middle of each zone
static uint8_t __attribute__((unused)) KG31_zone(int16_t val)
{
	if(val <= CHANNEL_MIN_100)
		return 0;
	uint8_t zone = ((uint32_t)(val - CHANNEL_MIN_100) * 6) / (CHANNEL_MAX_100 - CHANNEL_MIN_100 + 1);
	return zone > 5 ? 5 : zone;
}

static uint8_t __attribute__((unused)) KG31_speed()
{
	int16_t val = Channel_data[CH9];
	uint8_t zone = KG31_zone(val);
	if(zone > KG31_state[4] && KG31_zone(val - KG31_HYSTERESIS) == KG31_state[4])
		return KG31_state[4];
	if(zone < KG31_state[4] && KG31_zone(val + KG31_HYSTERESIS) == KG31_state[4])
		return KG31_state[4];
	return zone;
}

static void __attribute__((unused)) KG31_read_inputs(uint8_t *in)
{
	in[0] = CH5_SW ? 1 : 0;
	in[1] = KG31_3pos(CH6);
	in[2] = KG31_3pos(CH7);
	in[3] = CH8_SW ? 1 : 0;
	in[4] = KG31_speed();
	in[5] = KG31_3pos(CH10);
}

// Returns the key to press, KG31_NO_KEY if none. One input is handled per call.
static uint8_t __attribute__((unused)) KG31_poll()
{
	uint8_t in[KG31_NUM_INPUTS];
	KG31_read_inputs(in);
	if(KG31_settle)
	{	// switches already in position at start up send nothing
		KG31_settle--;
		memcpy(KG31_state, in, KG31_NUM_INPUTS);
		memcpy(KG31_last, in, KG31_NUM_INPUTS);
		return KG31_NO_KEY;
	}
	if(memcmp(in, KG31_last, KG31_NUM_INPUTS))
	{	// not stable yet
		memcpy(KG31_last, in, KG31_NUM_INPUTS);
		return KG31_NO_KEY;
	}
	for(uint8_t i = 0; i < KG31_NUM_INPUTS; i++)
		if(in[i] != KG31_state[i])
		{
			KG31_state[i] = in[i];
			switch(i)
			{
				case 0:	// On/Off, press when the switch goes high
					if(in[i]) return KG31_ONOFF;
					break;
				case 1:	// Light, high=on, low=off
					if(in[i]) return in[i] == 2 ? KG31_LIGHT_ON : KG31_LIGHT_OFF;
					break;
				case 2:	// Dim, high=up, low=down
					if(in[i]) return in[i] == 2 ? KG31_DIM_UP : KG31_DIM_DOWN;
					break;
				case 3:	// Wind, press when the switch goes high
					if(in[i]) return KG31_WIND;
					break;
				case 4:	// Speed, press on each zone change
					return KG31_SPEED1 + in[i];
				case 5:	// Timer, press on each position change: low=2h, middle=4h, high=6h
					return in[i] == 1 ? KG31_TIMER2H : (in[i] == 0 ? KG31_TIMER4H : KG31_TIMER6H);
			}
		}
	return KG31_NO_KEY;
}

// XN297L enhanced packet: address, 10 bit PCF (7 bit length, 2 bit PID, no_ack), payload, CRC.
// Built here instead of XN297_WriteEnhancedPayload to control the PID and add the 6 bit tail the remote sends.
static void __attribute__((unused)) KG31_build_packet(uint8_t key)
{
	// remote ID: byte 0 = 0x80 + RF channel, byte 1 = option or derived from the module ID
	uint8_t id0 = 0x80 + hopping_frequency[0];
	uint8_t id1 = option ? (uint8_t)option : rx_tx_addr[3];

	packet[0] = 0x00;
	packet[1] = (id1 << 4) | (id0 >> 4);
	packet[2] = (id0 << 4) | pgm_read_byte_near(&KG31_keys[key][0]);
	packet[3] = pgm_read_byte_near(&KG31_keys[key][1]);
	packet[4] = pgm_read_byte_near(&KG31_keys[key][2]);
	packet[5] = 0x01;
	packet[6] = 0;
	for(uint8_t i = 0; i < KG31_PAYLOAD_SIZE - 1; i++)
		packet[6] ^= packet[i];

	uint8_t *buf = &packet[KG31_PAYLOAD_SIZE];
	uint8_t last = 0;
	crc = 0xFFFF;
	XN297_scramble_init();
	// address
	buf[last++] = XN297_crc_scramble(id0);
	buf[last++] = XN297_crc_scramble(id1);
	for(uint8_t i = 0; i < 3; i++)
		buf[last++] = XN297_crc_scramble(0x00);
	// PCF
	buf[last++] = XN297_crc_scramble((KG31_PAYLOAD_SIZE << 1) | (KG31_pid >> 1));
	uint8_t carry = KG31_pid << 7;							// PID LSB, no_ack=0
	// payload, bit reversed, shifted by the 2 remaining PCF bits
	for(uint8_t i = 0; i < KG31_PAYLOAD_SIZE; i++)
	{
		uint8_t b = bit_reverse(packet[i]);
		buf[last++] = XN297_crc_scramble(carry | (b >> 2));
		carry = b << 6;
	}
	// last 2 payload bits
	crc16_update(carry, 2);
	carry ^= (xn297_lfsr >> 24) & 0xC0;
	// CRC, scrambled with the 16 scramble bits that follow
	crc = ~crc ^ (xn297_lfsr >> 14);
	buf[last++] = carry | (crc >> 10);
	buf[last++] = crc >> 2;
	buf[last] = (crc << 6) | 0x14;							// tail 010100 sent by the remote
}

static uint8_t KG31_key;

uint16_t KG31_callback()
{
	if(packet_count == 0)
	{	// idle
		KG31_key = KG31_poll();
		if(KG31_key == KG31_NO_KEY)
			return KG31_POLL_PERIOD;
		packet_count = KG31_TRAINS_PER_PRESS * KG31_PACKETS_PER_TRAIN;
	}
	if(packet_count % KG31_PACKETS_PER_TRAIN == 0)
	{	// new train
		KG31_build_packet(KG31_key);
		XN297_SetPower();
	}
	XN297_SendPayload(&packet[KG31_PAYLOAD_SIZE], KG31_PACKET_SIZE);
	packet_count--;
	if(packet_count % KG31_PACKETS_PER_TRAIN)
		return KG31_PACKET_PERIOD;
	// end of train
	KG31_pid = (KG31_pid + 1) & 0x03;
	return KG31_TRAIN_PERIOD - (KG31_PACKETS_PER_TRAIN - 1) * KG31_PACKET_PERIOD;
}

void KG31_init()
{
	BIND_DONE;	// no bind, pair the fan to the remote ID with the fan's own procedure
	XN297_Configure(XN297_CRCDIS, XN297_SCRAMBLED, XN297_1M);
	XN297_SetTXAddr((uint8_t*)"\x00\x00\x00\x00\x00", 5);	// sets the preamble, the address is in the payload
	hopping_frequency[0] = RX_num;							// RF channel of the remote, 0..63 = 2400..2463MHz
	XN297_RFChannel(hopping_frequency[0]);
	XN297_SetTxRxMode(TX_EN);
	packet_count = 0;
	KG31_pid = 0;
	KG31_key = KG31_NO_KEY;
	memset(KG31_state, 0, KG31_NUM_INPUTS);
	KG31_settle = KG31_SETTLE_POLLS;
}

#endif
/*
KG31 remote, Marckee PP-KG31-2.4G, used by Claro and Crestar DC ceiling fans
----------------------------------------------------------------------------
XN297L 1Mb Scrambled, enhanced packet (10 bit PCF), CRC
No bind, no hopping, no counter: the remote sends the same packet for a given button every time.
RF channel: fixed per remote, differs between remotes
Address: ID0 ID1 00 00 00 (air order), ID0 = 0x80 + RF channel (inferred), ID1 differs per remote
PCF: length 7, PID incremented between trains, no_ack 0
Timing: a press is 5 trains 29ms apart, a train is 9 identical packets 1.51ms apart
The remote sends 6 more bits after the CRC: 010100

Payload 7 bytes: 00 P1 P2 P3 P4 01 P6
P1 = ID1<<4 | ID0>>4
P2 = ID0<<4 | key code high, P3 P4 = key code
P6 = XOR(P0..P5)

Key codes (P2 low nibble, P3, P4)
On/Off      0 00 0F
Light on    0 00 CF   also steps the colour temperature
Light off   3 00 30
Dim up      0 C0 C0
Dim down    3 00 C0
Wind        0 00 CC
Speed 1     0 00 03
Speed 2     0 00 0C
Speed 3     0 00 30
Speed 4     0 00 C0
Speed 5     0 03 00
Speed 6     0 0C 00
Timer 2h    0 30 0C
Timer 4h    3 00 0C
Timer 6h    0 00 F0
F/R (reverse) sent nothing when pressed with the fan off.

Example, a remote with ID1 = 5C on channel 20 (ID0 = 94), Light on: payload 00 C9 40 00 CF 01 47
PID 0 on air after the preamble 71 0F 55: 77 ED 4B EA 85 B2 E5 42 CD 2E B0 68 2A F8 CD 54
*/
