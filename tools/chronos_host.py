# SPDX-License-Identifier: Apache-2.0
"""Host SPI driver for CHRONOS-4 (cocotb async driver + RP2350 protocol reference)."""

from __future__ import annotations
from typing import List, Sequence

# Host SPI Commands
HCMD_IMEM_WR  = 0x01
HCMD_IMEM_RD  = 0x02
HCMD_BUS_WR   = 0x03
HCMD_BUS_RD   = 0x04
HCMD_CSR_WR   = 0x05
HCMD_CSR_RD   = 0x06
HCMD_STATUS   = 0x07
HCMD_RUN_CTRL = 0x08

# Global Bus Word Addresses
GADDR_TX_FIFO0  = 0x200
GADDR_TX_FIFO1  = 0x201
GADDR_TX_FIFO2  = 0x202
GADDR_TX_FIFO3  = 0x203
GADDR_RX_FIFO0  = 0x204
GADDR_RX_FIFO1  = 0x205
GADDR_RX_FIFO2  = 0x206
GADDR_RX_FIFO3  = 0x207
GADDR_FIFO_STAT = 0x208
GADDR_EVENTS    = 0x209
GADDR_CTRL      = 0x20A
GADDR_SYNC_EN   = 0x20B
GADDR_TRACE     = 0x20C
GADDR_CYCLE_CNT = 0x20D


class ChronosHostCocotb:
    """Bit-accurate Mode-0 Host SPI driver for cocotb testbenches.

    Pins:
      ui_in[0] = HOST_SCLK
      ui_in[1] = HOST_MOSI
      ui_in[2] = HOST_CS_N
      uo_out[0] = HOST_MISO
    """

    def __init__(self, dut, half_period_cycles: int = 3):
        self.dut = dut
        self.hp = half_period_cycles  # SCLK half-period in system clk cycles (>=3 for 2-FF sync)
        self._proto_in_mask = 0       # Preserve ui_in[7:3] set by protocol stimulus!

    def set_proto_in(self, val5: int) -> None:
        self._proto_in_mask = (val5 & 0x1F) << 3
        cur = int(self.dut.ui_in.value) & 0x07
        self.dut.ui_in.value = self._proto_in_mask | cur

    def _drive_spi(self, sclk: int, mosi: int, cs_n: int) -> None:
        cur_hi = int(self.dut.ui_in.value) & 0xF8
        self.dut.ui_in.value = cur_hi | ((cs_n & 1) << 2) | ((mosi & 1) << 1) | (sclk & 1)

    async def init_idle(self) -> None:
        from cocotb.triggers import ClockCycles
        self._drive_spi(0, 0, 1)
        await ClockCycles(self.dut.clk, 4)

    async def xfer_bytes(self, tx_bytes: Sequence[int]) -> List[int]:
        """Execute one SPI Mode-0 frame (CS_N low -> shift bytes -> CS_N high)."""
        from cocotb.triggers import ClockCycles

        rx_bytes: List[int] = []
        # Assert CS_N low and wait for 2-FF synchronizer
        self._drive_spi(0, 0, 0)
        await ClockCycles(self.dut.clk, self.hp + 2)

        for b in tx_bytes:
            rx = 0
            for bit_i in range(7, -1, -1):
                mosi = (b >> bit_i) & 1
                # Setup MOSI with SCLK=0
                self._drive_spi(0, mosi, 0)
                await ClockCycles(self.dut.clk, self.hp)
                # Rising SCLK edge: slave samples MOSI; master samples MISO
                miso = int(self.dut.uo_out.value) & 1
                rx = (rx << 1) | miso
                self._drive_spi(1, mosi, 0)
                await ClockCycles(self.dut.clk, self.hp)
            # Falling edge after last bit of byte
            self._drive_spi(0, 0, 0)
            rx_bytes.append(rx)

        # Wait a few cycles for final write pulse to commit before deasserting CS_N
        await ClockCycles(self.dut.clk, self.hp + 2)
        self._drive_spi(0, 0, 1)
        await ClockCycles(self.dut.clk, 4)
        return rx_bytes

    @staticmethod
    def _u32_to_be(w: int) -> List[int]:
        return [(w >> 24) & 0xFF, (w >> 16) & 0xFF, (w >> 8) & 0xFF, w & 0xFF]

    @staticmethod
    def _be_to_u32(bs: Sequence[int]) -> int:
        return ((bs[0] << 24) | (bs[1] << 16) | (bs[2] << 8) | bs[3]) & 0xFFFFFFFF

    async def write_imem(self, core: int, addr: int, words: Sequence[int]) -> None:
        frame = [HCMD_IMEM_WR, core & 3, addr & 0xFF]
        for w in words:
            frame.extend(self._u32_to_be(w))
        await self.xfer_bytes(frame)

    async def read_imem(self, core: int, addr: int, count: int) -> List[int]:
        # [CMD][core][addr][dummy][4*count bytes]
        frame = [HCMD_IMEM_RD, core & 3, addr & 0xFF, 0x00] + [0x00] * (4 * count)
        rx = await self.xfer_bytes(frame)
        return [self._be_to_u32(rx[4 + 4 * i : 8 + 4 * i]) for i in range(count)]

    async def write_bus(self, addr: int, words: Sequence[int]) -> None:
        frame = [HCMD_BUS_WR, (addr >> 8) & 0x3, addr & 0xFF]
        for w in words:
            frame.extend(self._u32_to_be(w))
        await self.xfer_bytes(frame)

    async def read_bus(self, addr: int, count: int = 1) -> List[int]:
        frame = [HCMD_BUS_RD, (addr >> 8) & 0x3, addr & 0xFF, 0x00] + [0x00] * (4 * count)
        rx = await self.xfer_bytes(frame)
        return [self._be_to_u32(rx[4 + 4 * i : 8 + 4 * i]) for i in range(count)]

    async def write_csr(self, core: int, csr: int, val: int) -> None:
        frame = [HCMD_CSR_WR, core & 3, csr & 0xF] + self._u32_to_be(val)
        await self.xfer_bytes(frame)

    async def read_csr(self, core: int, csr: int) -> int:
        frame = [HCMD_CSR_RD, core & 3, csr & 0xF, 0x00, 0, 0, 0, 0]
        rx = await self.xfer_bytes(frame)
        return self._be_to_u32(rx[4:8])

    async def get_status(self) -> int:
        rx = await self.xfer_bytes([HCMD_STATUS, 0x00, 0, 0, 0, 0])
        return self._be_to_u32(rx[2:6])

    async def set_run(self, run_mask: int, reset_mask: int = 0) -> None:
        val = ((reset_mask & 0xF) << 4) | (run_mask & 0xF)
        await self.xfer_bytes([HCMD_RUN_CTRL, val])

    async def push_tx_fifo(self, core: int, words: Sequence[int]) -> None:
        await self.write_bus(GADDR_TX_FIFO0 + (core & 3), words)

    async def pop_rx_fifo(self, core: int, count: int = 1) -> List[int]:
        out = []
        for _ in range(count):
            out.append((await self.read_bus(GADDR_RX_FIFO0 + (core & 3), 1))[0])
        return out
