"""Independent, pin-level checks for SPI firmware output and its receive path.

F5 in full: the firmware knows only mode 0, and it releases chip select after every
byte. Every check below runs the same transfer and the same assertions; only the
mode and the number of bytes differ.
"""

from pathlib import Path
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

from pinmon.spi import SPITarget, modes_on_wire, self_test, validate

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
from chronos_asm import assemble, CSR_MAP, pack_pin_cfg
from chronos_host import ChronosHostCocotb, GADDR_FIFO_STAT, GADDR_SYNC_EN

# No value reads the same in both bit orders, and commands differ from replies.
COMMAND = (0xB1, 0x6C, 0x27)
REPLY = (0x5C, 0xE3, 0x91)

# Generous: 24 bits fit even at 100 kHz. Reaching the limit is not an error in
# itself; the assertions then judge whatever is on the pins.
CAPTURE_LIMIT_CYCLES = 20_000
QUIET_CYCLES = 200


async def _reset(dut):
    cocotb.start_soon(Clock(dut.clk, 16666, unit="ps").start())
    dut.ena.value = 1
    dut.ui_in.value = 4
    dut.uio_in.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 10)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 5)
    host = ChronosHostCocotb(dut, half_period_cycles=5)
    await host.init_idle()
    return host


async def _prepare(host, mode, payload):
    """Firmware interface. A firmware fix may change this function, not the assertions.

    The mode and the length are offered as assembly constants, which the assembler
    ignores if the source does not use them. All bytes (one per word, bits [31:24])
    are in the TX FIFO before the core starts, so "FIFO empty" also marks the end.
    """
    source = (ROOT / "firmware/spi_master.asm").read_text()
    await host.write_imem(0, 0, assemble(source, {
        "SPI_MODE": mode, "SPI_CPOL": mode >> 1, "SPI_CPHA": mode & 1,
        "SPI_LEN": len(payload)}))
    await host.write_csr(0, CSR_MAP["PIN_CFG"], pack_pin_cfg(
        in_base=0, out_base=8, side_base=9, side_width=2))
    await host.write_csr(0, CSR_MAP["OUT_MASK"], (1 << 8) | (1 << 9) | (1 << 10))
    await host.write_bus(GADDR_SYNC_EN, [0xFFFE])  # MISO bypasses its synchronizer
    await host.push_tx_fifo(0, [byte << 24 for byte in payload])


async def _read_received(host):
    """Return every received byte: one per RX FIFO word, in bits [7:0]."""
    status = (await host.read_bus(GADDR_FIFO_STAT))[0]
    level = 4 if status & 8 else status & 3
    return tuple(word & 0xFF for word in await host.pop_rx_fifo(0, level))


async def _transfer(dut, mode, payload, reply):
    """Run one transfer against an SPI target; return (pin samples, received bytes)."""
    host = await _reset(dut)
    await _prepare(host, mode, payload)
    target = SPITarget(mode, reply)
    samples = []

    async def target_and_capture():
        quiet = 0
        for cycle in range(CAPTURE_LIMIT_CYCLES):
            await RisingEdge(dut.clk)
            await Timer(1, unit="ns")
            pins = int(dut.uo_out.value)
            cs_n, sck, mosi = (pins >> 3) & 1, (pins >> 2) & 1, (pins >> 1) & 1
            miso = target.step(cs_n, sck, mosi)
            dut.uio_in.value = miso
            samples.append((cycle, cs_n, sck, mosi, miso))
            finished = cs_n and len(target.received) >= len(payload)
            quiet = quiet + 1 if finished else 0
            if quiet == QUIET_CYCLES:
                return

    capture = cocotb.start_soon(target_and_capture())
    await host.set_run(1)
    await capture
    return _after_bring_up(samples), await _read_received(host)


def _after_bring_up(samples):
    """Drop the samples before the firmware first drives CS high.

    Every output is 0 until the core starts, so CS reads as asserted there. Nothing
    may be clocked in that time.
    """
    first = next((i for i, sample in enumerate(samples) if sample[1]), None)
    assert first is not None, "SPI chip select never went high"
    assert not any(sample[2] for sample in samples[:first]), (
        "SPI clock ran before chip select was first deasserted")
    return samples[first:]


async def _check_transfer(dut, mode, payload, reply):
    samples, received = await _transfer(dut, mode, payload, reply)
    on_wire = modes_on_wire(samples)
    try:
        # Also covers the mode, whole terminated frames, MOSI, MISO and CS framing.
        validate(samples, mode=mode, tx=payload, rx=reply, one_frame=True)
    except ValueError as error:
        raise AssertionError(
            f"SPI mode {mode} requested, pins follow {list(on_wire)}: {error}") from error
    assert on_wire == (mode,), f"SPI mode {mode} requested, pins follow {list(on_wire)}"
    assert received == reply, (
        f"SPI mode {mode} firmware received {[hex(b) for b in received]}, "
        f"target sent {[hex(b) for b in reply]}")


@cocotb.test()
async def test_spi_decoder_self_test(dut):
    self_test()


@cocotb.test()
async def test_spi_single_byte_control(dut):
    """Control for every F5 test: same checks, one mode 0 byte in each direction."""
    await _check_transfer(dut, 0, COMMAND[:1], REPLY[:1])


@cocotb.test(expect_fail=True)
async def test_F5_spi_keeps_cs_asserted_across_bytes(dut):
    await _check_transfer(dut, 0, COMMAND, REPLY)


@cocotb.test(expect_fail=True)
async def test_F5_spi_mode_1(dut):
    await _check_transfer(dut, 1, COMMAND, REPLY)


@cocotb.test(expect_fail=True)
async def test_F5_spi_mode_2(dut):
    await _check_transfer(dut, 2, COMMAND, REPLY)


@cocotb.test(expect_fail=True)
async def test_F5_spi_mode_3(dut):
    await _check_transfer(dut, 3, COMMAND, REPLY)
