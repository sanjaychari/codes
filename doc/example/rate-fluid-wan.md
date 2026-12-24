# Finite-buffer fluid WAN

## Run the example

From the CODES root with an existing CMake build configured for ROSS, run

```sh
cmake --build build --target model-net-rate-fluid-wan -j 4
mpirun -np 1 ./build/src/model-net-rate-fluid-wan --sync=1 -- \
    build/doc/example/rate-fluid-wan.yaml
cat rate-fluid-flow-summary.csv
```

The example sends 12 GB and 4 GB to terminal 5 from different sources.
The summary records application start, unique bytes delivered, last-byte
delivery time and flow completion time (FCT). An incomplete transfer has
`completed=0` and `NA` for finish and FCT. Increase `simulation.end_time`
if the experiment requires all transfers to finish. Each switch reports
its final backlog and cumulative dropped bytes. Set `debug: 1` to log
committed queue samples. Sort by switch and `end_s` for parallel runs.

## Inputs and migration

Keep the topology YAML and five-column flow CSV. For example,

```csv
start_time,flow_id,source_terminal,destination_terminal,size
0 s,1,0,5,12 GB
1 s,2,2,5,4 GB
```

Use Mbps or Gbps for capacities, MB or GB for data, and s or ms for
start times. Units are decimal. Queue sizes also accept Mb or Gb.
Summary columns retain the input units for homogeneous data and times,
and use MB or ms for mixed inputs.

Remove the legacy pause_enabled and watermark keys from existing configs.
They are ignored. The section in the example uses

```yaml
sections:
  rate_fluid_wan:
    topology_file: "rate-fluid-wan-topology.yaml"
    flow_file: "rate-fluid-wan-flows.csv"
    link_latency: "1 ms"
    steps_per_link: 4
    mss_bytes: 1460
    debug: 0
    flow_summary_file: "rate-fluid-flow-summary.csv"
```

Use the same payload segment size as the reference transport. The default
initial window is ten segments. Link budgets count payload bytes only.
For the nine-flow, 2015 GB Experiment 1 input, retain its 5 ms latency
and use a 300 s horizon for complete runs. The original 120 s horizon
can truncate the longest transfer. A message size of 256 bytes suffices
for this model. Larger values increase the memory cost of the event pool.

## Event and queue semantics

The model batches byte ranges over a common time step. Divide link latency
by steps_per_link and round to the nearest nanosecond to get the step.
A hop takes steps_per_link steps. Start times are rounded to nanoseconds
and aligned upward to a step boundary. FCT includes any alignment delay.
Link capacity per step rounds to whole bytes and must be at least one byte.
Increase steps_per_link to check sensitivity, especially for short transfers
and small queues. This resolution affects both losses and completion times.

1. FLOW_START activates a sender. WINDOW_UPDATE processes all ACKs for the
   step in transmission order, checks timeouts and computes demand from
   the window divided by smoothed RTT. Outstanding bytes consume window
   credit. Active flows share their source NIC up to their individual demands.
2. DATA_ARRIVAL carries a sequence range and transmission serial to the
   next switch. QUEUE_UPDATE serves older FIFO batches on each egress
   first. Spare service goes to new arrivals in the same interval. Batches
   advance one link latency per hop, with delivery at the end of the final
   interval. Idle switches stop scheduling updates.
3. All egresses draw on one shared buffer. Free space after service is
   split in proportion to the unserved arrivals at each port. Within a
   batch, service and admission are proportional to arriving bytes per
   flow, with deterministic integer rounding. Each flow retains its prefix
   in transmission order. Only the unadmitted suffix is dropped. For
   example, if a full queue drains 40 bytes and two flows send 60 and 20
   bytes, they retain 30 and 10 bytes and lose 30 and 10 bytes.
4. DELIVERY merges overlapping byte ranges. Completion occurs when the
   destination has every byte. ACK_FEEDBACK takes the forward path's
   propagation delay in reverse, assuming symmetric propagation and
   negligible ACK bandwidth. A later acknowledged transmission exposes
   gaps on the fixed FIFO route. The sender retries missing ranges before
   new data. A timeout covers tail losses. Old transmission IDs protect
   against delayed ACKs after a retry.

The sender approximates CUBIC. Slow start grows with acknowledged bytes.
A gap reduces the window by a factor of 0.7 with a two-segment floor,
once for the transmissions outstanding at loss detection. Subsequent ACKs
drive growth toward a cubic target (C = 0.4, time in seconds) with a
linear growth floor. Timeouts reset the window to one segment and back
off the timer. The model omits packet headers, explicit duplicate ACK
thresholds, reverse-path queues, packet reordering and detailed TCP recovery.
Use a separate TCP reference for empirical comparisons.

## Verification

With BUILD_TESTING enabled, run

```sh
cmake --build build --target rate-fluid-transport-test
ctest --test-dir build -R '^rate-fluid-transport$' --output-on-failure
```

Alternatively, run the standalone tests without MPI or ROSS.

```sh
c++ -std=c++17 tests/rate-fluid-transport-test.cxx -o /tmp/rate-fluid-test
/tmp/rate-fluid-test
```

The checks cover service before overflow, cross-port sharing, gap recovery,
tail loss, duplicate delivery and byte conservation over two bottlenecks.
For rollback testing repeat the example with ROSS 8.1.1 and `--sync=6`.
Optimistic execution saves a copy of the local state per speculative
event until commit or reversal. Account for the extra memory when sizing
parallel jobs. For a two-rank Experiment 1 run, the tested configuration
used `pe_mem_factor: 32768`, `message_size: 256` and `--sync=3 --gvt-interval=2`.
Compare summaries sorted by flow ID because MPI rank order can differ.
