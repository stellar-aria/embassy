# embassy-ra

An [Embassy](https://embassy.dev) HAL for Renesas RA microcontrollers. Work in progress.

## Supported

Only the RA8M2 (`r7ka8m2jf` feature), on both cores, running Secure:

- **Clocks** (`rcc`): a checked clock plan (`rcc::plan`, host-tested against the group A limits) and the bring-up
  sequence from the User's Manual, up to `rcc::Config::pll_1ghz`: CPUCLK0 at 1 GHz from a 24 MHz crystal, CPUCLK1 at
  250 MHz. The caches are left as `init_primary` found them.
- **GPIO** (`gpio`): `Output`, `Input` and `Flex` over the PORT and PFS registers, with `embedded-hal` 1.0 traits.
  Every port pin of the chip gets a singleton; a package feature (`pkg-bga289`, `pkg-bga224`, `pkg-bga169`,
  `pkg-hlqfp176`) limits them to the pins that package bonds out.
- **Interrupts**: `bind_interrupts!` binds handlers to the NVIC slots `IEL0`..`IEL95`; `icu::bind` routes an ICU event
  to a slot of the current core (IELSRn, and the event's ICU_COMMON.INTSELR bit for that core).
- **Time**: an `embassy-time` driver at 62.5 MHz on GPT320 (`time-driver-gpt320`, for the M85) or GPT321
  (`time-driver-gpt321`, for the M33). It needs PCLKD at 250 MHz, as `pll_1ghz` gives, and takes slots `IEL0`..`IEL2` of
  its core.
- **IPC** (`ipc`): signals 0–7 and 32-bit words through the message FIFO, both ways, async.
- **DMA** (`dma`): each core has its own 8-channel DMAC, so `DMAC00`..`DMAC07` are this core's channels on either
  core. `Dma::new(p.DMAC00, Irqs)` takes a channel and its completion slot (`IELn => dma::InterruptHandler`);
  `memcpy`, and event-paced `read`/`write` (unsafe: raw register pointers) are async. Dropping a transfer stops the
  channel. With the M85 D-cache on, sources are cleaned and destinations invalidated around each transfer; don't write
  bytes that share a cache line with a DMA destination while it runs.
- **DTC** (`dtc`): `Dtc::new(p.DTC0)` starts this core's DTC with a per-image vector table. `dtc.run(Irqs, event,
  info)` attaches a `TransferInfo` (normal mode, one unit per event) to a slot (`IELn => dtc::InterruptHandler`) and
  completes after the last transfer.
- **SPI** (`spi`): SPI0 and SPI1 (`SPI0_B`, `SPI1_B`) as masters, with `embedded-hal` 1.0 `SpiBus`.
  `Spi::new_blocking(p.SPI0_B, sck, mosi, miso, config)` for blocking transfers, or `Spi::new(.., tx_dma, rx_dma,
  config)` to move data by DMA as well (async, with `embedded-hal-async` `SpiBus` for u8, u16 and u32). 8-, 16- and 32-bit words, all four
  modes, either bit order; the bit rate is the fastest at or below `Config::frequency` from PCLKA (`Spi::frequency()`
  reports it). Frames go back to back (a burst with no inter-frame delay), so chip select is a GPIO (for example
  through `embassy-embedded-hal`'s `SpiDevice`). Pin traits (`SckPin`, `MosiPin`, `MisoPin`, `CsPin`) come from the
  manual's pin-function tables; one SPI's pins must share a pin group (`_A`, `_B`, `_C`, User's Manual 20.6), or the
  constructor panics, and they get the drive capability the SPI timing assumes (Table 62.63). With the M85 D-cache on,
  DMA receives the frames that land in a partly covered cache line into the driver's own buffer, so data next to a
  receive buffer may be written during a transfer.
- **ADC** (`adc`): the 16-bit converter (both units, `ADC_B`) in SAR mode with 12-bit results.
  `Adc::new_blocking(p.ADC_B, config)` or `Adc::new(p.ADC_B, Irqs, config)` (`IELn => adc::InterruptHandler`, for async
  reads) clock it from PCLKA (ADCLK ≤ 50 MHz), set the conversion timing for that clock, and self-calibrate both
  units. `read`/`blocking_read` convert one channel, `read_many` up to 8 in one scan (all on one unit; a mix is
  `Error::UnitMismatch`). Channels: analog pins (`AnalogPin::new(p.P000).channel()`, from the manual's ASEL rows),
  `Channel::vref()` (internal reference, 0.77–0.84 V), `Channel::temperature()` with a running `Temperature` (die
  temperature in °C from the factory calibration; pass the part's `CalPoint`), and `blocking_self_diagnosis`.
- **I2C** (`i2c`): IIC0–IIC2 as masters with 7-bit addresses, `embedded-hal` 1.0 and `embedded-hal-async` `I2c`.
  `I2c::new_blocking(p.IIC2, scl, sda, config)`, or `I2c::new(.., Irqs, config)` for async transfers, with the
  instance's four events bound to four slots (`IELa => i2c::RxiHandler<IIC2>; IELb => i2c::TxiHandler<IIC2>;
  IELc => i2c::TeiHandler<IIC2>; IELd => i2c::EeiHandler<IIC2>`). The bus speed is the fastest at or below
  `Config::frequency` (up to 1 MHz) that meets its mode's SCL timing, from PCLKB. A NACK, a lost arbitration or a
  stuck bus (the hardware timeout) ends a transfer with an error and a stop condition, resetting the module if the
  bus doesn't free; `Config::pullup` turns on the pins' (weak) internal pull-ups. On the EK-RA8M2, IIC1 (P512/P511)
  goes to Pmod 1 and Grove 2, and to on-board parts: a PI4IOE5V6408 I/O expander at 0x43 (which `i2c_device` reads)
  and a GreenPAK at 0x20 (answering 0x20–0x23).
- **SSIE** (`ssie`): SSIE0 as an I²S or TDM (4/6/8 channels) master, 16-, 24- or 32-bit samples, streaming both ways
  through DMA rings. `Ssie::new(p.SSIE0, p.GPT322, bck, lrck, txd, rxd, tx_dma, rx_dma, tx_ring, rx_ring, config)`;
  `write`/`read` whole frames, or `split()` into a `Writer` and a `Reader` for separate tasks (they are `Send`).
  Samples are `u16` for 16-bit data (the FIFO takes halfword accesses), `u32` for 24-bit (in bits 23:0) and 32-bit.
  A ring is a power of two from 64 to 2048 samples, aligned to its size in bytes, and at least 1 ms long. The DMA
  interrupts at every half ring, so a task may stall for up to half a ring without a gap. A stream starts (and
  restarts) on a frame boundary: the first sample is channel 0. A writer that falls behind gets `Error::Underrun`
  (the ring is zeroed: silence until the next write), a reader `Error::Overrun`; the next call resynchronises. A
  hardware FIFO error, or a ring's DMA stopped by a transfer error, restarts SSIE (46.6.6) and each direction reports
  its error once. The master clock is GPT channel 2's output (GTIOC2A, taken internally, at most 50 MHz): with no
  audio oscillator the sample rate is the closest PCLKD allows (48 kHz → 47 637 Hz under `pll_1ghz`), reported by
  `sample_rate()`; rates start at 8 kHz. On the EK-RA8M2 the group B pins (P112–P115) are on the unpopulated J1
  header; a jumper across J1-17/J1-18 (P115 TXD, P114 RXD) would loop TX into RX.
- **OSPI** (`ospi`): OSPI0 driving an octal NOR flash in 1S-1S-1S and 8D-8D-8D. `Ospi::new` / `new_with_reset(p.OSPI0_B,
  sclk, cs, sio0..sio7, dqs, [reset,] config)`, optionally `.with_interrupts::<C, E>(Irqs)` for async; then
  `ospi::flash::OspiFlash::new(ospi, profile)` implements `embedded-storage` `NorFlash` (blocking, and async with
  interrupts). Profiles: `Mx25lw51245g` (the EK-RA8M2's flash, tested) and `S28hl512t` (Rose's, from its datasheet,
  not yet run on hardware). `enter_d8(Calibration { pattern_offset })` switches to octal DDR with automatic DS
  calibration (the driver keeps a 16-byte pattern at that offset); `exit_d8()` goes back. Reads, and code (XIP:
  call `map_addr(offset) | 1`), go through the memory map at 0x8000_0000 (CS0) or 0x9000_0000 (CS1); programs and
  erases drop the prefetch buffer and the D-/I-cache lines they change. With the D-cache on, programs briefly
  borrow a free MPU region (an uncached window; any region overlapping it is off for those microseconds; all
  restored after; privileged code only). Writes are 16-byte units, programmed once
  per erase (the parts' ECC chunk). `OspiFlash::new` brings back a part left in 8D (reset pin, or in-band resets).
  After a reset it waits up to the profile's recovery time (MX: 100 ms, an interrupted erase) for the part to
  answer. `Config::vcc2_1v8` selects the 1.8 V limits (SDR 50 MHz). A `DsTimeout` is fatal (Table 44.8): drop the
  flash and take it again. The S28 profile refuses a part not in its factory (hybrid, bottom) sector layout.
  On the EK-RA8M2 the flash is on **CS1** (P104), so at 0x9000_0000; SCLK is 55.6 MHz in 1S and 83.3 MHz in 8D
  (OCTACLK from PLL1Q). The MX25LW51245G stores data pair-swapped between modes (D1 D0 D3 D2, seen on hardware):
  read in the mode you wrote in. The profiles never write OTP or non-volatile device settings (MX NV-CR2, WPSEL,
  TB; S28 `…N` registers). Hardware tests touch only the top 1 MB (offsets 0x03F0_0000–0x03FF_FFFF).
- **USB device** (`usb`): `embassy-usb-driver` for USBFS (full speed) and USBHS (high speed, or full speed with
  `HsConfig { high_speed: false }`), one driver over Renesas's pipe controller. `usb::Driver::new_fs(p.USBFS, Irqs,
  p.P814, p.P815)` needs USBCLK = 48 MHz from PLL2 (`rcc::Config::pll_1ghz_usb`); `usb::Driver::new_hs(p.USBHS,
  Irqs, config)` runs its PHY from the main oscillator, which must be 12, 20, 24 or 48 MHz. Both can run at once (the
  USBCLK switch happens only when USBCLK actually changes, and refuses while USBHS runs). `_with_vbus` constructors
  sense VBUS (USB_VBUS P407 / USBHS_VBUS P408); without one the device attaches when enabled. Endpoint 0 takes 8, 16,
  32 or 64 B (`max_packet_size_0`). Endpoints map to pipes: up to 5 bulk (8/16/32/64 B at full speed, 512 B at high
  speed), 4 interrupt (≤ 64 B), 2 isochronous (USBFS ≤ 256 B, USBHS ≤ 1023 B at full speed / 1024 B at high speed;
  `bInterval` sets PIPEPERI.IITV); the allocator refuses what the hardware can't carry. A device built for high speed
  has 512-byte bulk endpoints, which a full-speed-only port can't use: for such ports build it with `HsConfig {
  high_speed: false }` and 64-byte endpoints. SET_ADDRESS is answered by the hardware (the stack still sees it); LPM
  tokens are STALLed (USBHS, bcdUSB 0x0210 without LPM). FIFO transfers are CPU copies (no DMA yet): bulk echo ~0.9 MB/s
  at full speed, ~34 MB/s at high speed (both directions, EK-RA8M2, I-cache on); isochronous 1024-byte packets every
  microframe without loss. Code runs from MRAM, so turn the I-cache on (`SCB::enable_icache`, the application's
  choice): with it off, high-speed isochronous OUT keeps up only in some code layouts (seen losing 13 of 64
  packets). On the EK-RA8M2 the device role needs P500 low (J11, USBFS) or PD07 low (J7, USBHS).
  Host-side tests: `tests/ra-usb-host` (nusb, plus raw usbfs ioctls for isochronous) through `tests/ra/run-usb.sh
  usb_fs`, `usb_fs_ep0_8`, `usb_hs`, `usb_hs_fs`; install `99-embassy-ra-usb.rules` for access.
- **SDRAM** (`sdram`): the SDRAM controller at 0x6800_0000 (up to 128 MiB), 16- or 32-bit. A `sdram::Config` (geometry
  and datasheet timings in ps) becomes the controller's settings at the actual SDCLK: every timing rounded up, the
  refresh interval down, and a part too slow for the clock is an error, not a silent miss. `Config::is42s16320f(Grade,
  BusWidth)` is built in (Rose: two IS42S16320F-7 on 32 bits, 128 MiB). SDCLK comes from BCLKA:
  `rcc::Config::pll_1ghz_sdram` is `pll_1ghz_usb` (PLL2 at 1920 MHz, Q = 480 MHz) with BCLKA = PLL2Q / 4 = 120 MHz.
  Not 133 MHz: the SDRAM interface's minimum cycle is 7.52 ns (Table 62.49, so at most 132.98 MHz, which `plan` enforces
  along with SDCLK ≤ ICLK), and 7.5 ns leaves no read margin. BCKADIVCR has no /3 or /5, whatever Table 9.2 lists;
  without BCLKA, SDCLK is BCLK. `Sdram::new_32bit(p.SDRAM, Pins32 { a2, …, a16, dq0, …, dq31, dqm0, …, dqm3, sdclk, cke,
  sdcs, ras, cas, we }, config)` (every SDRAM function has one pin; `Pins16` for 16 bits; SDCLK on high-speed high
  drive, the rest high, as the AC timings are characterized) runs the setting procedure (Fig 15.48, after 100 µs of
  clock). Once per reset: the controller's initialization registers are write-once, so after a drop (or after a
  program that started this one used it) `new` returns `Error::AlreadyInitialized`. `memory()` lends the region as
  words, and `enter_self_refresh()` returns a guard (Fig 15.49) that the borrow keeps apart from `memory()`; a failed
  entry leaves access on, and `memory()` panics if a guard was forgotten. The region is Normal write-back cacheable
  (the default map): self-refresh and drop write the D-cache back first (a write-back to a disabled area is lost) and
  drop what it fetched meanwhile; DMA to or from it uses the `dma` module's cache maintenance. BCLKA can't change
  while the SDRAM is live, and the clock bring-up stops an SDRAM a previous program left live before touching SDCLK.
  Status: the controller (clocking, setting procedure, refresh, self-refresh, the leftover-SDRAM bring-up) is tested
  on the EK-RA8M2, which has no SDRAM; the memory itself waits for Rose (`tests/ra/src/bin/sdram_rose.rs`).
- **ELC software events** (`elc::software_event(n)`): `icu::Event::ELC_SWEVT0`/`ELC_SWEVT1`, for starting a DTC or DMA
  transfer from software.

## Two cores

One binary and one executor per core:

1. The M85 runs `init_primary(config)`: clocks, the shared state, its time driver.
2. It starts the M33 with `cpu::start_secondary(vector_address)`. Where the M33 image lives, and who puts it there, is up
   to the application (the examples and tests load it into SRAM with `probe-rs download`).
3. The M33 runs `init_secondary()`: it checks the shared state (panicking with `embassy-ra: no primary` or
   `embassy-ra: layout mismatch`) and starts its own time driver. It never touches the clocks.

Both images must:

- define a `SHARED` memory region at the same address and link with `-Tembassy-ra-shared.x` (in the HAL's build
  output), which places the HAL's shared state there;
- keep the M33's S-Cache off (it would cache the shared state; the HAL panics if it finds it on);
- leave IPC semaphore 0 to the HAL. It is the cross-core lock for the shared state and for the registers both cores
  write (PFS/PWPR, a port's PCNTR1, MSTPCRx, INTSELR).

**The runtime claim** (`claim`): both `init`s hand out every singleton, and drivers claim what they use when they are
created: pins, the time driver's timer, IEL slots (per core), ICU events (an event interrupts one core, so binding it
claims it), DMA channels (per core), peripherals such as an SPI channel. A claim the
other core holds makes the constructor panic, naming the owner; `claim::try_claim` asks without panicking. Dropping a
driver releases its claims.

## Registers

The register crate, `renesas-ra-metapac`, is generated by `ra-data` (a separate repository, not yet published) from
Renesas's SVD and is a path dependency for now (`../../ra-data/build/renesas-ra-metapac`). To regenerate it:

```sh
cd ../ra-data
./fetch-pack.sh                          # the pinned RA_DFP pack, checked by sha256
cargo run -p ra-data-gen -- extract      # SVD → data/registers/*.yaml
cargo run -p ra-data-gen -- generate     # → build/renesas-ra-metapac
```

The pin-function table (`data/chips/R7KA8M2JF-pinfunctions.yaml`: each pin's peripheral functions by PSEL code) is
parsed from the User's Manual's section 20.6 tables, converted to markdown, with
`cargo run -p ra-data-gen -- pinfunctions <ch20 markdown>`; the result is committed, the manual isn't.

Drivers reach every Renesas register through the PAC's typed fields (`w.set_spe(true)`, `r.read().tdre()`), never
hand-written bit masks or computed addresses. The generator drops the SVD's enums whose variants are only numerals
(`'0'`, `'01'`, `'1xx'`), so fields are plain bools and integers, and the transforms in `data/transforms/` fix the
SVD's shape where it gets in the way: register and field arrays (`ICU.DELSR[n]`, `IPC.CH[n]`, `PORT.PCNTR3.POSR[pin]`,
the ADC's per-unit bits), fields the SVD leaves out (reserved bits that must be written 1, IPC's CLR bits), and the
USBFS block given USBHS's shape. The configuration words (clock dividers, PLLs, SPI/I²C/SSIE/ADC/DMAC/OSPI set-up,
PmnPFS) are built by small functions pinned by host tests against the values the earlier bit-mask code wrote; simple
writes set their fields inline (`write(|w| w.set_trreq(true))`). `scripts/raw-regs.sh` lists any hand-written register
access left; the sites that stay on purpose carry a `raw-reg:` comment (a whole file: `//! raw-reg-file:` in its module
doc): Arm core registers (cache maintenance, MPU, MSCR: not in Renesas's SVD); VSCR's address handed to the no-TCM
voltage-switch `asm!` block; flash-resident calibration and version data; the OSPI memory window and the flash chip's
own status bits; RAM buffers, DMA scratch words and the shared-state markers; diagnostic dumps of a whole register;
values that aren't register bits (ADC channel numbers, the USB driver's own event bits, a counter half-value); and
test-only literals.

## Tests

Host tests (the clock plan, DMA chunking, SPI divider and command encoding, and the like):

```sh
cargo test --features r7ka8m2jf --target x86_64-unknown-linux-gnu --lib
```

Hardware tests run from SRAM on an EK-RA8M2 through its on-board J-Link, with `probe-rs` 0.31 and the target
description in `tests/ra` (see `tests/ra/README.md`):

```sh
cd ../tests/ra
for t in hello clocks clocks_from_running_pll clocks_from_running_pll2 clocks_with_caches_on clocks_dtcm_stack \
         gpio pfs_relocked gpio_reset_state timer time_priority alarm_across_wrap half_and_wrap \
         dma_memcpy dma_memcpy_dcache dma_memcpy_neighbour dma_recreate dma_dtcm dma_event dma_cancel \
         dma_chunk_events dma_event_claim dtc_swevt dtc_two peripherals_take ipc_recreate \
         spi_loopback spi_modes spi_rate spi_pins spi_dma spi_dma_cancel spi_dma_neighbour \
         adc_diag adc_vref adc_temp adc_pin adc_async i2c_nack i2c_stuck i2c_pins i2c_async i2c_device \\
         ssie_clocks ssie_pins ssie_stream ssie_errors \\
         ospi_pins ospi_id ospi_flash ospi_d8 ospi_recover ospi_xip ospi_async; do
    cargo run --release --bin $t || break
done
for t in dual_hello dual_start dual_claim dual_claim_dcache dual_rmw_race dual_time dual_ipc dual_ipc_overflow \
         dual_pcntr_race dual_scache dual_event_claim dual_dma dual_dma_event; do
    ./run-dual.sh $t || break
done
```

The dual-core tests pair an M85 bin here with an M33 bin of the same name in `tests/ra-m33`; see `tests/ra/README.md`.

The examples are in `examples/ra8m2`: `blinky` on the M85, and `dual_blinky` with its M33 half in `examples/ra8m2-m33`
(`./run-dual.sh dual_blinky blinky_m33`).

## Licence

MIT OR Apache-2.0, like the rest of Embassy. The register data in `renesas-ra-metapac` is derived from Renesas's SVD,
whose licence limits its use to Renesas products.
