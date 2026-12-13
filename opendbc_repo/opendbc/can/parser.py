import math
import numbers
from collections import defaultdict, deque
from collections.abc import Sequence
from dataclasses import dataclass, field

from opendbc.car.carlog import carlog
from opendbc.can.dbc import DBC, Signal


MAX_BAD_COUNTER = 5
CAN_INVALID_CNT = 5


@dataclass
class MessageState:
  address: int
  name: str
  size: int
  signals: list[Signal]
  ignore_alive: bool = False
  ignore_checksum: bool = False
  ignore_counter: bool = False
  frequency: float = 0.0
  timeout_threshold: float = 1e5  # default to 1Hz threshold
  vals: list[float] = field(default_factory=list)
  all_vals: list[list[float]] = field(default_factory=list)
  timestamps: deque[int] = field(default_factory=lambda: deque(maxlen=500))
  counter: int = 0
  counter_fail: int = 0
  first_seen_nanos: int = 0
  last_warning_log_nanos: int = 0
  _signal_names: tuple[str, ...] = field(init=False, default=())
  _checksum_sigs: tuple[tuple[Signal, object, bool], ...] = field(init=False, default=())
  _counter_sigs: tuple[Signal, ...] = field(init=False, default=())
  _min_bytes: int = field(init=False, default=0)
  _fast_specs: tuple[tuple, ...] = field(init=False, default=())

  def __post_init__(self) -> None:
    if self.signals:
      self._signal_names = tuple(s.name for s in self.signals)
      if not self.ignore_checksum:
        self._checksum_sigs = tuple(
          (s, s.calc_checksum, bool(getattr(s.calc_checksum, "_readonly", False)))
          for s in self.signals if s.calc_checksum is not None
        )
      if not self.ignore_counter:
        self._counter_sigs = tuple(s for s in self.signals if s.type == 1)
      self._min_bytes = max(s._byte_end_excl for s in self.signals)
      self._fast_specs = tuple(
        (i, s._fast_mode, s._byte_start, s._byte_end_excl, s._shift, s._mask,
         s._sign_bit, s._sign_sub, s.factor, s.offset)
        for i, s in enumerate(self.signals)
      )

  def rate_limited_log(self, last_update_nanos: int, msg: str) -> None:
    if (last_update_nanos - self.last_warning_log_nanos) >= 1_000_000_000:
      carlog.warning(f"CANParser: {hex(self.address)} {self.name} {msg}")
      self.last_warning_log_nanos = last_update_nanos

  def parse(self, nanos: int, dat: bytes) -> bool:
    if self.first_seen_nanos == 0:
      self.first_seen_nanos = nanos

    signals = self.signals
    if not signals:
      self.timestamps.append(nanos)
      if self.frequency < 1e-5 and len(self.timestamps) >= 3:
        dt = (self.timestamps[-1] - self.timestamps[0]) * 1e-9
        if (dt > 1.0 or (self.timestamps.maxlen is not None and len(self.timestamps) >= self.timestamps.maxlen)) and dt != 0:
          self.frequency = min((len(self.timestamps) - 1) / dt, 100.0)
          self.timeout_threshold = (1_000_000_000 / self.frequency) * 10
      return True

    if self._checksum_sigs or self._counter_sigs:
      checksum_failed = False
      for sig, crc_fn, readonly in self._checksum_sigs:
        tmp = sig.get_raw_value(dat)
        if sig._sign_bit and (tmp & sig._sign_bit):
          tmp -= sig._sign_sub
        expected_checksum = crc_fn(self.address, sig, dat if readonly else bytearray(dat))
        if tmp != expected_checksum:
          checksum_failed = True
          if (nanos - self.last_warning_log_nanos) >= 1_000_000_000:
            self.rate_limited_log(nanos, f"checksum failed: received {hex(tmp)}, calculated {hex(expected_checksum)}")

      counter_failed = False
      if self._counter_sigs:
        counter = 0
        for sig in self._counter_sigs:
          tmp = sig.get_raw_value(dat)
          if sig._sign_bit and (tmp & sig._sign_bit):
            tmp -= sig._sign_sub
          counter |= tmp << sig.counter_shift
          counter_sig = sig
        counter_failed = not self.update_counter(counter, counter_sig.max_counter)

      # must have good counter and checksum to update data
      if checksum_failed or counter_failed:
        return False

    vals = self.vals
    if not vals:
      n_sigs = len(signals)
      vals = [0.0] * n_sigs
      self.vals = vals
      self.all_vals = [[] for _ in range(n_sigs)]
    all_vals = self.all_vals

    if len(dat) >= self._min_bytes:
      from_bytes = int.from_bytes
      for i, mode, b0, b1_excl, shift, mask, sign_bit, sign_sub, factor, offset in self._fast_specs:
        if mode == 1:
          tmp = (dat[b0] >> shift) & mask
        elif mode == 2:
          tmp = ((dat[b0] | (dat[b0 + 1] << 8)) >> shift) & mask
        elif mode == 3:
          tmp = (from_bytes(dat[b0:b1_excl], 'little') >> shift) & mask
        elif mode == 4:
          tmp = (from_bytes(dat[b0:b1_excl], 'big') >> shift) & mask
        else:
          tmp = signals[i].get_raw_value(dat)
        if sign_bit and (tmp & sign_bit):
          tmp -= sign_sub
        v = tmp * factor + offset
        vals[i] = v
        all_vals[i].append(v)
    else:
      for i, sig in enumerate(signals):
        tmp = sig.get_raw_value(dat)
        if sig._sign_bit and (tmp & sig._sign_bit):
          tmp -= sig._sign_sub
        v = tmp * sig.factor + sig.offset
        vals[i] = v
        all_vals[i].append(v)

    self.timestamps.append(nanos)

    if self.frequency < 1e-5 and len(self.timestamps) >= 3:
      dt = (self.timestamps[-1] - self.timestamps[0]) * 1e-9
      if (dt > 1.0 or (self.timestamps.maxlen is not None and len(self.timestamps) >= self.timestamps.maxlen)) and dt != 0:
        self.frequency = min((len(self.timestamps) - 1) / dt, 100.0)
        self.timeout_threshold = (1_000_000_000 / self.frequency) * 10
    return True

  def update_counter(self, cur_count: int, max_counter: int) -> bool:
    if (self.counter + 1) % (max_counter + 1) != cur_count:
      self.counter_fail = min(self.counter_fail + 1, MAX_BAD_COUNTER)
    elif self.counter_fail > 0:
      self.counter_fail -= 1
    self.counter = cur_count
    return self.counter_fail < MAX_BAD_COUNTER

  def valid(self, current_nanos: int, bus_timeout: bool) -> bool:
    if self.ignore_alive:
      return True
    if not self.timestamps:
      return False
    if (current_nanos - self.timestamps[-1]) > self.timeout_threshold:
      return False
    return True


class VLDict(dict):
  def __init__(self, parser):
    super().__init__()
    self.parser = parser

  def __missing__(self, key):
    self.parser._add_message(key)
    return self[key]


class CANParser:
  def __init__(self, dbc_name: str, messages: Sequence[tuple[str | int, float]], bus: int):
    self.dbc_name: str = dbc_name
    self.bus: int = bus
    self.dbc = DBC(dbc_name)

    self.vl: dict[int | str, dict[str, float]] = VLDict(self)
    self.vl_all: dict[int | str, dict[str, list[float]]] = {}
    self.ts_nanos: dict[int | str, dict[str, int]] = {}
    self.addresses: set[int] = set()
    self.seen_addresses: set[int] = set()
    self.dat: dict[int, bytes] = {}
    self.message_states: dict[int, MessageState] = {}

    for name_or_addr, freq in messages:
      if isinstance(name_or_addr, numbers.Number):
        msg = self.dbc.addr_to_msg.get(int(name_or_addr))
      else:
        msg = self.dbc.name_to_msg.get(name_or_addr)
      if msg is None:
        raise RuntimeError(f"could not find message {name_or_addr!r} in DBC {dbc_name}")
      if msg.address in self.addresses:
        raise RuntimeError("Duplicate Message Check: %d" % msg.address)

      self._add_message(name_or_addr, freq)

    self.can_invalid_cnt: int = CAN_INVALID_CNT
    self.last_nonempty_nanos: int = 0
    self._last_update_nanos: int = 0
    self._last_invalid_log_nanos: int | None = None
    self._dirty_vl_all_addrs: set[int] = set()
    self.last_updated_addrs: set[int] | None = None
    self._update_seq: int = 0
    self._cached_n_states: int = -1
    self._cached_ignore_alive: bool = True
    self._cached_bus_timeout_thr: float = 500 * 1_000_000
    self._cached_check_states: tuple[MessageState, ...] = ()
    self._cached_unlearned: list[MessageState] = []

  def _add_message(self, name_or_addr: str | int, freq: float | None = None,
                   ignore_counter: bool = False, ignore_checksum: bool = False) -> None:
    if isinstance(name_or_addr, numbers.Number):
      msg = self.dbc.addr_to_msg.get(int(name_or_addr))
    else:
      msg = self.dbc.name_to_msg.get(name_or_addr)
    assert msg is not None
    assert msg.address not in self.addresses

    self.addresses.add(msg.address)
    signal_names = list(msg.sigs.keys())
    signals_dict = {s: 0.0 for s in signal_names}
    dict.__setitem__(self.vl, msg.address, signals_dict)
    dict.__setitem__(self.vl, msg.name, signals_dict)
    self.ts_nanos[msg.address] = {s: 0 for s in signal_names}
    self.ts_nanos[msg.name] = self.ts_nanos[msg.address]

    state = MessageState(
      address=msg.address,
      name=msg.name,
      size=msg.size,
      signals=list(msg.sigs.values()),
      ignore_alive=freq is not None and math.isnan(freq),
      ignore_checksum=ignore_checksum or (self.dbc.checksum_state.ignore_checksum if self.dbc.checksum_state else False),
      ignore_counter=ignore_counter or (self.dbc.checksum_state.ignore_counter if self.dbc.checksum_state else False),
    )
    vl_all_dict: defaultdict[str, list[float]] = defaultdict(list)
    if state.signals:
      n_sigs = len(state.signals)
      state.vals = [0.0] * n_sigs
      state.all_vals = [[] for _ in range(n_sigs)]
      for s_name, lst in zip(state._signal_names, state.all_vals, strict=True):
        vl_all_dict[s_name] = lst
    self.vl_all[msg.address] = vl_all_dict
    self.vl_all[msg.name] = vl_all_dict
    if freq is not None and freq > 0:
      state.frequency = freq
    else:
      # if frequency not specified, assume 1Hz until we learn it
      freq = 1
    state.timeout_threshold = (1_000_000_000 / freq) * 10

    self.message_states[msg.address] = state
    self._cached_n_states = -1

  def _refresh_state_cache(self) -> None:
    states = self.message_states.values()
    ignore_alive = True
    thr = 500 * 1_000_000
    check_states: list[MessageState] = []
    unlearned: list[MessageState] = []
    for st in states:
      if not st.ignore_alive:
        ignore_alive = False
      if st.timeout_threshold > 0 and st.timeout_threshold < thr:
        thr = st.timeout_threshold
      if (not st.ignore_alive) or st._counter_sigs:
        check_states.append(st)
      if st.frequency < 1e-5:
        unlearned.append(st)
    self._cached_n_states = len(self.message_states)
    self._cached_ignore_alive = ignore_alive
    self._cached_bus_timeout_thr = thr
    self._cached_check_states = tuple(check_states)
    self._cached_unlearned = unlearned

  def _ensure_state_cache(self) -> None:
    if len(self.message_states) != self._cached_n_states:
      self._refresh_state_cache()
    elif self._cached_unlearned:
      for st in self._cached_unlearned:
        if st.frequency >= 1e-5:
          self._refresh_state_cache()
          break

  @property
  def bus_timeout(self) -> bool:
    self._ensure_state_cache()
    return (not self._cached_ignore_alive) and ((self._last_update_nanos - self.last_nonempty_nanos) > self._cached_bus_timeout_thr)

  @property
  def can_valid(self) -> bool:
    self._ensure_state_cache()
    valid = True
    counters_valid = True
    invalid_messages = None
    now_ns = self._last_update_nanos
    for state in self._cached_check_states:
      if state.counter_fail >= MAX_BAD_COUNTER:
        counters_valid = False
        state.rate_limited_log(now_ns, f"counter invalid, {state.counter_fail=} {MAX_BAD_COUNTER=}")
      if not state.ignore_alive:
        ts = state.timestamps
        if not ts or (now_ns - ts[-1]) > state.timeout_threshold:
          valid = False
          if invalid_messages is None:
            invalid_messages = set()
          invalid_messages.add(state.address)

    if invalid_messages and (self._last_invalid_log_nanos is None or
                             now_ns - self._last_invalid_log_nanos >= 10_000_000_000):
      messages = ', '.join(f"{hex(addr)} {self.message_states[addr].name}" for addr in sorted(invalid_messages))
      carlog.warning(f"CANParser: bus {self.bus} not valid (timeout or missing): {messages}")
      self._last_invalid_log_nanos = now_ns

    # TODO: probably only want to increment this once per update() call
    self.can_invalid_cnt = 0 if valid else min(self.can_invalid_cnt + 1, CAN_INVALID_CNT)
    return self.can_invalid_cnt < CAN_INVALID_CNT and counters_valid

  def update(self, strings, sendcan: bool = False):
    if strings and not isinstance(strings[0], list | tuple):
      strings = [strings]

    message_states = self.message_states
    dirty = self._dirty_vl_all_addrs
    if dirty:
      for addr in dirty:
        for lst in message_states[addr].all_vals:
          lst.clear()
      dirty.clear()

    bus = self.bus
    seen_addresses = self.seen_addresses
    seen_add = seen_addresses.add
    states_get = message_states.get
    dat_map = self.dat

    updated_addrs: set[int] = set()
    updated_add = updated_addrs.add

    for entry in strings:
      t = entry[0]
      frames = entry[1]
      bus_empty = True
      for address, dat, src in frames:
        if src != bus:
          continue
        bus_empty = False
        if len(dat) <= 64:
          if address not in seen_addresses:
            seen_add(address)
        else:
          continue
        state = states_get(address)
        if state is None:
          continue
        if state.parse(t, dat):
          dat_map[address] = dat if type(dat) is bytes else bytes(dat)
          updated_add(address)

      if not bus_empty:
        self.last_nonempty_nanos = t

      self._last_update_nanos = t

    if updated_addrs:
      vl = self.vl
      ts_nanos = self.ts_nanos
      dirty_add = dirty.add
      for address in updated_addrs:
        state = message_states[address]
        sig_names = state._signal_names
        if sig_names:
          vl_addr = vl[address]
          ts_addr = ts_nanos[address]
          vals = state.vals
          ts_last = state.timestamps[-1]
          for i, name in enumerate(sig_names):
            vl_addr[name] = vals[i]
            ts_addr[name] = ts_last
          dirty_add(address)

    self._update_seq += 1
    self.last_updated_addrs = updated_addrs
    return updated_addrs


class CANDefine:
  def __init__(self, dbc_name: str):
    dbc = DBC(dbc_name)

    dv = defaultdict(dict)
    for val in dbc.vals:
      sgname = val.name
      address = val.address
      msg = dbc.addr_to_msg.get(address)
      if msg is None:
        raise KeyError(address)
      msgname = msg.name
      parts = val.def_val.split()
      values = [int(v) for v in parts[::2]]
      defs = parts[1::2]
      dv[address][sgname] = dict(zip(values, defs, strict=True))
      dv[msgname][sgname] = dv[address][sgname]

    self.dv = dict(dv)
