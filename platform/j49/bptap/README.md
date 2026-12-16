# bptap: the gen 2's backplate UART, read-only

The backplate reports the near and far PIRs, temperature, humidity, light
and the wires to nlclient over `/dev/ttyO2`, which nlclient owns.
`bptap.ko` copies what crosses that UART to two character devices without
changing it, and `bplog` prints the copied frames:

- `/dev/backplate-rx`: bytes the backplate sent, and bytes put into the
  receive queue with `TIOCSTI` (nestlocal's motion reports)
- `/dev/backplate-tx`: bytes nlclient sent to the backplate

The module needs no kprobes: it holds the tty open and points that one tty
at copies of its line discipline's `receive_buf` and its driver's `write`
that copy the bytes and call the originals. `rmmod bptap` puts the originals
back.

nestlocal carries the module (`utils/build-firmware.sh` builds it into
`build/j49/bptap.ko`), loads it at startup and reads `/dev/backplate-rx` for
the near and far PIRs and the light (`crates/nestlocal/src/thermostat/backplate.rs`). Each device has one
reader at a time, so `bplog` gets "Device or resource busy" while nestlocal
runs; stop nestlocal first to record.

## Build

On the build machine, as your own user, after `utils/build-firmware.sh`
has built the j49 kernel (`bplog` needs zig):

```sh
platform/j49/bptap/build.sh build/bptap
```

## Record

```sh
scp -O build/bptap/bptap.ko build/bptap/bplog root@NEST:/tmp/
ssh root@NEST
insmod /tmp/bptap.ko && dmesg | tail -n 1
/tmp/bplog | tee /tmp/bplog.txt
```

`dmesg` should end with `bptap: copying ttyO2 (line discipline n_tty, ...)`.
Each line of `bplog` is the time, the direction, the frame type, its length
and its payload in hex. `bplog -c` prints a frame only when its payload
changed; `bplog -t 5` only frames of type 5. Ctrl-C prints a count per type.
`rmmod bptap` when done.
