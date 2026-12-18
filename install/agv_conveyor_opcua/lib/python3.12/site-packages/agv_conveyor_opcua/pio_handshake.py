"""Máy trạng thái bắt tay PIO an toàn thời gian thực (TR_REQ -> READY -> BUSY -> COMPT)."""
from __future__ import annotations
from dataclasses import dataclass


@dataclass
class PioInputs:
    valid: bool
    es_ok: bool
    ho_avbl: bool
    l_req: bool
    u_req: bool
    ready: bool


@dataclass
class PioOutputs:
    tr_req: bool = False
    busy: bool = False
    compt: bool = False
    run_onboard_belt: bool = False


class PioHandshakeMachine:
    IDLE = "IDLE"
    WAIT_READY = "WAIT_READY"
    TRANSFERRING = "TRANSFERRING"
    WAIT_COMPLETE_ACK = "WAIT_COMPLETE_ACK"
    DONE = "DONE"
    FAILED = "FAILED"

    def __init__(self) -> None:
        self.state = self.IDLE
        self.action = ""
        self.started_at = 0.0
        self.timeout_s = 30.0
        self.error_code = ""
        self.detail = ""

    def start(self, action: str, now: float, timeout_s: float = 30.0) -> None:
        self.state = self.WAIT_READY
        self.action = action.upper()
        self.started_at = now
        self.timeout_s = max(5.0, float(timeout_s))
        self.error_code = ""
        self.detail = f"starting {self.action}"

    def abort(self, reason: str = "aborted", error_code: str = "") -> None:
        self.state = self.FAILED
        self.error_code = error_code
        self.detail = reason

    def reset(self) -> None:
        self.state = self.IDLE
        self.error_code = ""
        self.detail = ""

    def step(self, inp: PioInputs, now: float, transfer_complete_flag: bool = False) -> PioOutputs:
        if self.state in (self.IDLE, self.DONE, self.FAILED):
            return PioOutputs()

        # Bảo vệ cắt cứng PIO: mất tín hiệu ES_OK / HO_AVBL hoặc mất PLC IO => dừng ngay lập tức (E022)
        if not inp.valid or not inp.es_ok or not inp.ho_avbl:
            self.abort("PIO safety interlock dropped (ES_OK/HO_AVBL)", error_code="E022")
            return PioOutputs()

        if (now - self.started_at) > self.timeout_s:
            self.abort(f"PIO handshake timeout in state {self.state}", error_code="E014")
            return PioOutputs()

        if self.state == self.WAIT_READY:
            if inp.ready:
                self.state = self.TRANSFERRING
                self.detail = "station READY -> transferring"
                return PioOutputs(tr_req=True, busy=True, run_onboard_belt=True)
            return PioOutputs(tr_req=True)

        if self.state == self.TRANSFERRING:
            if not inp.ready:
                self.abort("station dropped READY mid-transfer", error_code="E022")
                return PioOutputs()
            if transfer_complete_flag:
                self.state = self.WAIT_COMPLETE_ACK
                self.detail = "transfer complete -> COMPT high"
                return PioOutputs(tr_req=False, busy=False, compt=True, run_onboard_belt=False)
            return PioOutputs(tr_req=True, busy=True, run_onboard_belt=True)

        if self.state == self.WAIT_COMPLETE_ACK:
            if not inp.ready:
                self.state = self.DONE
                self.detail = "handshake DONE"
                return PioOutputs()
            return PioOutputs(compt=True)

        return PioOutputs()
