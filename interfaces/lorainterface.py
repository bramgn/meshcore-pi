
import asyncio
import os
from aiotools import current_taskgroup
import threading
import time
from binascii import unhexlify, hexlify
from collections import deque

from .interface import Interface
from configuration import ConfigView, get_config
from misc import load_radio_override, RADIO_OVERRIDE_FILE

from LoRaRF import SX126x

import logging
logger = logging.getLogger(__name__)

# DIO3 TCXO control settings
# SetDio3AsTcxoCtrl
#    DIO3_OUTPUT_1_6                        = 0x00        # DIO3 voltage output for TCXO: 1.6 V
#    DIO3_OUTPUT_1_7                        = 0x01        #                               1.7 V
#    DIO3_OUTPUT_1_8                        = 0x02        #                               1.8 V
#    DIO3_OUTPUT_2_2                        = 0x03        #                               2.2 V
#    DIO3_OUTPUT_2_4                        = 0x04        #                               2.4 V
#    DIO3_OUTPUT_2_7                        = 0x05        #                               2.7 V
#    DIO3_OUTPUT_3_0                        = 0x06        #                               3.0 V
#    DIO3_OUTPUT_3_3                        = 0x07        #                               3.3 V
#    TCXO_DELAY_2_5                         = 0x0140      # TCXO delay time: 2.5 ms
#    TCXO_DELAY_5                           = 0x0280      #                  5 ms
#    TCXO_DELAY_10                          = 0x0560      #                  10 ms

DIO3_VOLTAGE = {
    1.6: 0x00,
    1.7: 0x01,
    1.8: 0x02,
    2.2: 0x03,
    2.4: 0x04,
    2.7: 0x05,
    3.0: 0x06,
    3.3: 0x07
}

TCXO_DELAY = {
    2.5: 0x0140,
    5: 0x0280,
    10: 0x0560
}

class LoRaInterface(Interface):
    """
    Communicate with a directly connected LoRa interface

    """
    def __init__(self, config:ConfigView):
        super().__init__() 
        self._name = "SX126x device interface"

        # Flag to signal when data has been transmitted
        self.txdone = asyncio.Event()
        # Last transmit duration (ms)
        self.txtime = 0

        # Fetch all the config we need
        # Default config is UK/EU Narrow
        config.set_default(get_config({
            "frequency": 869618000, "sf": 8, "bw":62500, "cr":8,
            "txpower":22, "airtime": 10,
            # WaveShare SX1262 HAT for Raspberry Pi
            "spi":0, "cs": 0, "irq":16, "busy":20, "reset":18, "txen": 6
        }))

        self.freq = config.get("frequency")
        self.sf = config.get("sf")
        self.bw = config.get("bw")
        self.cr = config.get("cr")
        saved = load_radio_override()
        if saved:
            logger.info(f"Radio settings from the app ({RADIO_OVERRIDE_FILE}) replace the config file: {saved}")
            self.freq, self.bw, self.sf, self.cr = saved["frequency"], saved["bw"], saved["sf"], saved["cr"]
        self.txpower = config.get("txpower")
        self.txpower_applied = self.txpower      # what the chip is set to; set_txpower() changes txpower, transmit() applies it
        airtime = config.get("airtime", 10)

        spi = config.get("spi")
        cs = config.get("cs")
        irq = config.get("irq")
        busy = config.get("busy")
        reset = config.get("reset")
        txen = config.get("txen", -1)
        rxen = config.get("rxen", -1)
        wake = config.get("wake", -1)

        dio3_voltage = config.get("dio3.voltage", None)
        dio3_txco_delay = config.get("dio3.tcxo_delay", None)

        dio2_rfswitch = config.get("dio2.rfswitch", False)

        if (dio3_voltage is not None and dio3_txco_delay is None) or (dio3_voltage is None and dio3_txco_delay is not None):
            raise ValueError("Both dio3.voltage and dio3.tcxo_delay must be set to enable DIO3 control")

        self.LoRa = SX126x()

        if not self.LoRa.begin(spi, cs, reset, busy, irq, txen, rxen, wake):
            logger.error("LoRa interface did not start")
            # FIXME - need a better exception
            raise ValueError("LoRa interface did not start")

        self.LoRa.setFrequency(self.freq)
        self.LoRa.setTxPower(self.txpower)
        self.LoRa.setRxGain(self.LoRa.RX_GAIN_BOOSTED)
        # SF, BW, CR, LDRO (low data rate optimization; off)
        self.LoRa.setLoRaModulation(self.sf, self.bw, self.cr, False)

        # DIO3 as TCXO control (optional)
        if dio3_voltage is not None:
            d3v = DIO3_VOLTAGE.get(dio3_voltage, None)
            d3t = TCXO_DELAY.get(dio3_txco_delay, None)
            if d3v is None or d3t is None:
                raise ValueError("Invalid dio3.voltage or dio3.tcxo_delay value")

            self.LoRa.setDio3TcxoCtrl(d3v, d3t)

        # DIO2 as RF switch control (optional)
        if dio2_rfswitch:
            self.LoRa.setDio2RfSwitch(True)

        # LoRaRF's receive interrupt handler stores the IRQ status first and only then fetches the buffer
        # length and start (over SPI). Its onReceive callback runs last, so wait for it in rx_thread;
        # otherwise rx_thread reads a stale or half-updated buffer, and the two threads share the SPI bus.
        self._rx_done = threading.Event()
        self.LoRa.onReceive(self._rx_done.set)

        # The LoRaRF object keeps its buffer position and payload length in attributes that transmit() (event loop
        # thread) and rx_thread both change, and both use the SPI bus. A transmit that began while rx_thread was
        # still reading a received packet (typically an ACK arriving while our own ACK was being sent) left rx_thread
        # with the start of the outgoing packet instead of the received one. Hold this lock for every use of the chip.
        self._radio_lock = threading.RLock()

        self.LoRa.setLoRaPacket(self.LoRa.HEADER_EXPLICIT, 16, 255, True, False)
        self.LoRa.setSyncWord(0x12)

        # LED that lights up during a transmission (a name under /sys/class/leds; "" = off)
        led = config.get("txled", "ACT")
        self.txled = f"/sys/class/leds/{led}/brightness" if led else None
        if self.txled and not os.access(self.txled, os.W_OK):
            logger.info(f"TX led {led} is not writable, not using it")
            self.txled = None

        self.noise_samples = deque(maxlen=20)       # recent instantaneous RSSI readings (dBm)
        self.last_rssi = 0
        self.last_snr = 0

        self.airtime_dutycycle = airtime     # % duty cycle (default 10%)

        self.airtime_txtimestamp = deque([0,0,0,0,0], maxlen=5)
        self.airtime_txtime = deque([0,0,0,0,0], maxlen=5)

        logger.debug(f"Configured LoRa interface on SPI{spi}:{cs} for {self.freq/1000000:0.3f}MHz, BW: {self.bw/1000}KHz, SF: {self.sf}, CR: {self.cr}")

    # Receive thread
    def rx_thread(self):
        logger.debug("LoRa rx thread listening")

        self.LoRa.request(self.LoRa.RX_CONTINUOUS)
    
        s = ["STATUS_DEFAULT", "STATUS_TX_WAIT", "STATUS_TX_TIMEOUT", "STATUS_TX_DONE", "STATUS_RX_WAIT", "STATUS_RX_CONTINUOUS", "STATUS_RX_TIMEOUT", "STATUS_RX_DONE", "STATUS_HEADER_ERR", "STATUS_CRC_ERR", "STATUS_CAD_WAIT", "STATUS_CAD_DETECTED", "STATUS_CAD_DONE"]
        next_noise = 0
        while True:
            # A call to LoRa.wait() without a timeout causes it to simply
            # loop reading the SX126x status until something happens (ie, a
            # packet is received).
            #
            # In doing so, it will happily sit chewing up an entire CPU core.
            # Instead, we will call it with 1 nanosecond timeout, which
            # means it almost immediately returns with False, and we can
            # sleep for a millisecond before trying again. Given the speed
            # of LoRa, we won't miss anything, but CPU consumption goes down
            # from 100% of a core to a percent or so.
            #
            # Once we get a packet, wait() returns True and we can proceed
            # as if we'd called it without a timeout.
            while not self.LoRa.wait(timeout=0.000000001):
                time.sleep(0.001)
                if time.monotonic() >= next_noise:          # idle in receive: sample the instantaneous RSSI
                    next_noise = time.monotonic() + 0.25
                    try:
                        self.noise_samples.append(self.LoRa.rssiInst())
                    except Exception:
                        pass

            with self._radio_lock:
                # Let the interrupt handler finish (not set after a transmit, hence the timeout)
                self._rx_done.wait(0.1)
                self._rx_done.clear()

                status = self.LoRa.status()
                logger.debug(f"Status: {s[status]}")

                if status == self.LoRa.STATUS_RX_DONE:
                    logger.debug(f"Packet received, {self.LoRa.available()} bytes")

                    data = bytearray()

                    while self.LoRa.available():
                        data.append(self.LoRa.read())

                    rssi = self.LoRa.packetRssi()
                    snr = self.LoRa.snr()
                    self.last_rssi, self.last_snr = rssi, snr

                    self.eventloop.call_soon_threadsafe(self.rx_q.put_nowait, (data,rssi,snr))
                    logger.debug(f"Packet data, {hexlify(data).decode()}")
                    continue

                elif status == self.LoRa.STATUS_CRC_ERR:
                    logger.info("RX packet CRC error")
                    continue
                elif status == self.LoRa.STATUS_HEADER_ERR:
                    logger.info("RX packet header error")
                    continue

                elif status == self.LoRa.STATUS_TX_DONE:
                    self.eventloop.call_soon_threadsafe(self.tx_done, self.LoRa.transmitTime())

                self.LoRa.request(self.LoRa.RX_CONTINUOUS)

    def noise_floor(self):
        # Median of the recent readings, so a packet that is being received does not count; None until sampled
        samples = sorted(self.noise_samples)
        return samples[len(samples) // 2] if samples else None

    # FIXME race condition here - what is the proper timeout for a transmission?
    def tx_done(self, tx_time):
        self.txtime = tx_time
        self.txdone.set()

    def transmit_wait(self):
        # Based on the last 5 transmissions, are we within the duty cycle limit?
        tx_earliest = self.airtime_txtimestamp[0]

        # How long since the first transmission in the log?
        tx_period = time.time() - tx_earliest
        # Total time (ms)
        tx_total = sum(self.airtime_txtime)
        duty_cycle = 100*(tx_total/1000)/tx_period

        if tx_earliest > 0:
            # We have recorded 5 transmissions
            logger.debug(f"Duty cycle for last {len(self.airtime_txtimestamp)} transmissions: {duty_cycle:0.2f}%")

        # Sleep until the duty cycle would be less than 10% (or whatever airtime_dutycycle is)
        # Rather than wait until we hit the duty cycle limit and then sleep, if the duty cycle is half
        # the limit (eg, 5%), sleep for half the required time. If it's a quarter, sleep for 25% of the
        # required time. This will have the effect of spreading out the wait periods, rather than
        # transmitting a bunch of packets then a long pause
        for c in range(3):
            fraction = 1/(1<<c)     # 1/1, 1/2, 1/4
            airtime_dutycycle = self.airtime_dutycycle * fraction

            if duty_cycle > airtime_dutycycle:
                tx_min = (tx_earliest + (tx_total/1000)/(airtime_dutycycle / 100) - time.time()) * fraction

                if tx_min>0:
                    logger.debug(f"Sleep for {tx_min:0.2f} seconds for duty cycle compliance ({airtime_dutycycle}%)")
                    return tx_min

        return 0

    def set_txled(self, on):
        if self.txled:
            try:
                with open(self.txled, "w") as f:
                    f.write("1" if on else "0")
            except OSError:
                self.txled = None

    async def transmit(self, packetdata):
        logger.debug(f"Transmitting: {hexlify(packetdata).decode()}")
                
        self.txdone.clear()
        self.txtime = 0

        # Wait until rx_thread is not busy with the chip and has no received packet waiting to be read
        deadline = time.monotonic() + 1
        while True:
            if self._radio_lock.acquire(blocking=False):
                if not self.LoRa._statusIrq or time.monotonic() > deadline:
                    break
                self._radio_lock.release()
            await asyncio.sleep(0.003)
        try:
            if self.txpower != self.txpower_applied:     # changed by CMD_SET_RADIO_TX_POWER: apply it between packets
                self.LoRa.setStandby(self.LoRa.STANDBY_RC)
                self.LoRa.setTxPower(self.txpower)
                self.txpower_applied = self.txpower
                logger.info(f"TX power set to {self.txpower} dBm")
            self.set_txled(True)
            self.LoRa.beginPacket()
            self.LoRa.put(packetdata)
            self.LoRa.endPacket()
        finally:
            self._radio_lock.release()

        try:
            await asyncio.wait_for(self.txdone.wait(), 5)

            logger.debug("Transmit time: {0:0.2f} ms".format(self.txtime))

            self.airtime_txtimestamp.append(time.time())
            self.airtime_txtime.append(self.txtime)

        except TimeoutError:
            logger.debug("Transmit timed out")
    
        self.set_txled(False)
        self.txdone.clear()
        return self.txtime

    # Return a tuple containing frequency (kHz), bandwidth (Hz), spreading factor, coding rate,
    # tx power (dBm), maximum tx power (dBm)
    def set_txpower(self, dbm):
        self.txpower = max(-9, min(22, int(dbm)))     # the SX1262 range

    def get_radioconfig(self):
        return (self.freq//1000, self.bw, self.sf, self.cr, self.txpower, 22)

    async def start(self):
        self.eventloop = asyncio.get_running_loop()
        # Start the receiver in its own thread as it's not asynchronous, make it a daemon thread so it
        # doesn't stop the program terminating
        self.rxthread = threading.Thread(target=self.rx_thread, daemon=True)
        self.rxthread.start()
