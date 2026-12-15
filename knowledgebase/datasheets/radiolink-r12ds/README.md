# RadioLink R12DS 2.4 GHz receiver

The R12DS uses RadioLink's 2.4 GHz DSSS/FHSS link. It outputs 11 PWM channels in PWM mode or 12 channels over SBUS in SBUS/PWM mode. RadioLink lists the AT10II, AT10, AT9S Pro, AT9S, and AT9 as compatible transmitters. [RadioLink specifications](https://www.radiolink.com.cn/en/r12ds_specifications)

## Manufacturer files

- [R12DS user manual and specifications (PDF)](R12DS-user-manual.pdf). Pages 2–3 show the output connector and describe how the status LED indicates the selected mode. Page 7 lists the electrical specifications. [Official PDF](https://www.radiolink.com.cn/download/f909e16e611df832c55bc494aa9167ae-6721)
- [R12DS product photo (WebP)](R12DS-product-photo.webp). The pictured case is marked **R12DS V2.1**, **DSSS/FHSS**, and **Blue LED--S.BUS**, with two antennas and red and blue channel labels. [RadioLink product page](https://www.radiolink.com.cn/en/r12ds)

The downloaded manual lists **4.8–10 V DC**, while the current specification page and V2.1 case photo show **3.6–12 V DC**. Check the voltage range printed on the physical receiver before using either range as a wiring reference.

## ARIES receiver bench

The R12DS was considered for the bench before the receiver choice returned to the [RadioMaster ER8](../radiomaster-er8/README.md). The existing ARIES build selects CRSF and excludes SBUS. See the [ARIES target settings](../../../src/platform/ARIES/target/ARIESV3/target.h) and the [UART signal inversion notes](../../CRITICAL_KNOWLEDGE_GAPS_AND_ASSUMPTIONS.md#gap-2-rc-receiver-protocol--serial-inversion-realities) for the R12DS integration requirements.
