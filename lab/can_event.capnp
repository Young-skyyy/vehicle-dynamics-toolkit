@0xdd27a6d33d9c781b;
# Wire subset of openpilot cereal/log.capnp. Only receive CAN events.
struct Frame {
  address @0 :UInt32;
  busTime @1 :UInt16;
  dat @2 :Data;
  src @3 :UInt8;
}
struct Event {
  logMonoTime @0 :UInt64;
  kind @1 :UInt16;
  valid @2 :Bool = true;
  can @3 :List(Frame);
}
