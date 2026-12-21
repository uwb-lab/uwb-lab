DWM1001 50 Hz Binary Firmware Notice
===================================
All six DWM1001 boards must be flashed individually over SWD before running ~/uwb:
  - A0_50hz.hex     : Master Anchor (NODE_ID=0)
  - A1_50hz.hex     : Wall Anchor 1 (NODE_ID=1)
  - A2_50hz.hex     : Wall Anchor 2 (NODE_ID=2)
  - A3_50hz.hex     : Wall Anchor 3 (NODE_ID=3)
  - A4_50hz.hex     : Wall Anchor 4 (NODE_ID=4)
  - TAG_255_50hz.hex: Passive RX-Only TDoA Tag (NODE_ID=255)
  - TAG_5_50hz.hex  : Active TWR Slot-5 Tag (NODE_ID=5)

The 50 Hz RF timing know-how ships exclusively as compiled binary .hex files.
To obtain the compiled .hex firmware set, contact admin@uwb-lab.com (uwb-lab.com).
