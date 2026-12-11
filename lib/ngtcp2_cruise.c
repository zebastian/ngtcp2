/*
 * ngtcp2
 *
 * Copyright (c) 2021 ngtcp2 contributors
 *
 * Permission is hereby granted, free of charge, to any person obtaining
 * a copy of this software and associated documentation files (the
 * "Software"), to deal in the Software without restriction, including
 * without limitation the rights to use, copy, modify, merge, publish,
 * distribute, sublicense, and/or sell copies of the Software, and to
 * permit persons to whom the Software is furnished to do so, subject to
 * the following conditions:
 *
 * The above copyright notice and this permission notice shall be
 * included in all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND,
 * EXPRESS OR IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF
 * MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 * NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE
 * LIABLE FOR ANY CLAIM, DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION
 * OF CONTRACT, TORT OR OTHERWISE, ARISING FROM, OUT OF OR IN CONNECTION
 * WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.
 */
#include "ngtcp2_cruise.h"

#include <string.h>

#include "ngtcp2_conn_stat.h"
#include "ngtcp2_log.h"
#include "ngtcp2_macro.h"
#include "ngtcp2_rst.h"

/* The least and the most pacing rate, in bytes per second. */
#define NGTCP2_CRUISE_MIN_RATE 8000
#define NGTCP2_CRUISE_MAX_RATE ((uint64_t)1 << 34)
/* A window was pushed when its bytes were sent this many percent
   faster than they were delivered, and carried when they were
   delivered at this many percent of the rate they were sent at. */
#define NGTCP2_CRUISE_PUSH_PCT 110
#define NGTCP2_CRUISE_CARRY_PCT 97
/* Evidence is taken over a window of NGTCP2_CRUISE_WINDOW_ACKS
   acknowledgements' time, NGTCP2_CRUISE_WINDOW_MIN at least;
   NGTCP2_CRUISE_WINDOW_START before acknowledgements came. */
#define NGTCP2_CRUISE_WINDOW_ACKS 8
#define NGTCP2_CRUISE_WINDOW_MIN (20 * NGTCP2_MILLISECONDS)
#define NGTCP2_CRUISE_WINDOW_START (100 * NGTCP2_MILLISECONDS)
/* Seek ends after this many pushed windows in a row, or when it paces
   at this many times the most any window delivered, and that did not
   grow by NGTCP2_CRUISE_SEEK_GROW_PCT in a window. */
#define NGTCP2_CRUISE_SEEK_PUSHED 3
#define NGTCP2_CRUISE_SEEK_RUNAWAY 4
#define NGTCP2_CRUISE_SEEK_GROW_PCT 125
/* Seek starts at an initial window per NGTCP2_CRUISE_IW_RTT at
   most. */
#define NGTCP2_CRUISE_IW_RTT (25 * NGTCP2_MILLISECONDS)
/* A path of NGTCP2_CRUISE_TRAIN_RTT or more starts with a train of
   NGTCP2_CRUISE_TRAIN_PKTS packets, whose dispersion counts if
   NGTCP2_CRUISE_TRAIN_ACKS acknowledgements or more came. */
#define NGTCP2_CRUISE_TRAIN_RTT (100 * NGTCP2_MILLISECONDS)
#define NGTCP2_CRUISE_TRAIN_PKTS 160
#define NGTCP2_CRUISE_TRAIN_ACKS 4
/* The hold time: this long, or this many round trips. */
#define NGTCP2_CRUISE_HOLD_MIN (5 * NGTCP2_SECONDS)
#define NGTCP2_CRUISE_HOLD_RTTS 4
/* A lift starts at this gain, in thousandths, and doubles its excess
   after one that raised the rate by NGTCP2_CRUISE_LIFT_GOOD_PCT,
   up to NGTCP2_CRUISE_LIFT_GAIN_MAX_PM.  After one that did not,
   the next waits this many round trips, and this long at least. */
#define NGTCP2_CRUISE_LIFT_GAIN_PM 1250
#define NGTCP2_CRUISE_LIFT_GAIN_MAX_PM 2000
#define NGTCP2_CRUISE_LIFT_GOOD_PCT 110
#define NGTCP2_CRUISE_LIFT_WAIT_RTTS 8
#define NGTCP2_CRUISE_LIFT_WAIT_MIN (2 * NGTCP2_SECONDS)
/* The queue left standing to keep the link busy, in time at the rate,
   and the least share of the rate paced at while draining. */
#define NGTCP2_CRUISE_QUEUE_TARGET (2 * NGTCP2_MILLISECONDS)
#define NGTCP2_CRUISE_DRAIN_FLOOR_PCT 50
/* cwnd covers an outage this long, half a round trip at least. */
#define NGTCP2_CRUISE_OUTAGE (200 * NGTCP2_MILLISECONDS)
/* Windows pushed below this many percent of the rate for a window
   step the rate down; a lift tries the old rate for this long. */
#define NGTCP2_CRUISE_DOWN_PCT 90
#define NGTCP2_CRUISE_RECALL (30 * NGTCP2_SECONDS)
/* An RTT sample this much over the base shows a queue; one that
   stood this many windows shows the path's rate. */
#define NGTCP2_CRUISE_BUSY_QUEUE (10 * NGTCP2_MILLISECONDS)
#define NGTCP2_CRUISE_BUSY_WINDOWS 3
/* The base RTT is the least sample in this window and the last. */
#define NGTCP2_CRUISE_BASE_WIN (30 * NGTCP2_SECONDS)

/* cruise_bytes_in returns the bytes rate carries in d. */
static uint64_t cruise_bytes_in(uint64_t rate, ngtcp2_duration d) {
  d = ngtcp2_min(d, 100 * NGTCP2_SECONDS);

  return rate * (d / NGTCP2_MICROSECONDS) / 1000000;
}

/* cruise_rate_of returns the rate of bytes over d, UINT64_MAX if d is
   0. */
static uint64_t cruise_rate_of(uint64_t bytes, ngtcp2_duration d) {
  if (d == 0) {
    return UINT64_MAX;
  }

  if (bytes <= UINT64_MAX / NGTCP2_SECONDS) {
    return bytes * NGTCP2_SECONDS / d;
  }

  return bytes / ngtcp2_max(d / NGTCP2_SECONDS, 1);
}

/*
 * The ledger
 */

static void cruise_ledger_reset(ngtcp2_cruise_ledger *l,
                                ngtcp2_duration bin_len, ngtcp2_tstamp ts) {
  memset(l->bytes, 0, sizeof(l->bytes));
  l->bin_len = bin_len;
  l->head = 0;
  l->nbins = 1;
  l->head_ts = ts;
}

static void cruise_ledger_advance(ngtcp2_cruise_ledger *l, ngtcp2_tstamp ts) {
  uint64_t n;

  if (l->bin_len == 0 || ts < l->head_ts + l->bin_len) {
    return;
  }

  n = (ts - l->head_ts) / l->bin_len;
  if (n >= NGTCP2_CRUISE_LEDGER_BINS) {
    cruise_ledger_reset(l, l->bin_len, ts);
    return;
  }

  l->head_ts += n * l->bin_len;
  l->nbins = (size_t)ngtcp2_min(l->nbins + n, NGTCP2_CRUISE_LEDGER_BINS);

  for (; n; --n) {
    l->head = (l->head + 1) % NGTCP2_CRUISE_LEDGER_BINS;
    l->bytes[l->head] = 0;
  }
}

static void cruise_ledger_add(ngtcp2_cruise_ledger *l, ngtcp2_tstamp ts,
                              uint64_t bytes) {
  if (l->bin_len == 0) {
    return;
  }

  cruise_ledger_advance(l, ts);
  l->bytes[l->head] += bytes;
}

/* cruise_ledger_queue returns the queue the bytes in the ledger build at
   ts, sent into a bottleneck of rate. */
static uint64_t cruise_ledger_queue(const ngtcp2_cruise_ledger *l,
                                    uint64_t rate, ngtcp2_tstamp ts) {
  uint64_t q = 0, per_bin, drained;
  size_t i;

  if (l->bin_len == 0 || rate == 0) {
    return 0;
  }

  per_bin = cruise_bytes_in(rate, l->bin_len);

  for (i = l->nbins - 1; i > 0; --i) {
    q += l->bytes[(l->head + NGTCP2_CRUISE_LEDGER_BINS - i) %
                  NGTCP2_CRUISE_LEDGER_BINS];
    q = q > per_bin ? q - per_bin : 0;
  }

  q += l->bytes[l->head];
  drained = ts > l->head_ts ? cruise_bytes_in(rate, ts - l->head_ts) : 0;

  return q > drained ? q - drained : 0;
}

/*
 * Marks and evidence
 */

/* cruise_mark returns the i-th latest mark. */
static const ngtcp2_cruise_mark *cruise_mark(const ngtcp2_cc_cruise *cruise,
                                             size_t i) {
  return &cruise->marks[(cruise->marks_head + NGTCP2_CRUISE_MARKS - i) %
                        NGTCP2_CRUISE_MARKS];
}

static void cruise_add_mark(ngtcp2_cc_cruise *cruise, ngtcp2_tstamp ack_ts,
                            ngtcp2_tstamp sent_ts, ngtcp2_duration spacing) {
  const ngtcp2_cruise_mark *last;

  if (cruise->nmarks) {
    last = cruise_mark(cruise, 0);
    if (sent_ts <= last->sent_ts || ack_ts < last->ack_ts + spacing) {
      return;
    }

    cruise->marks_head = (cruise->marks_head + 1) % NGTCP2_CRUISE_MARKS;
  }

  cruise->marks[cruise->marks_head] = (ngtcp2_cruise_mark){
    .ack_ts = ack_ts,
    .sent_ts = sent_ts,
    .delivered = cruise->rst->delivered,
    .lost = cruise->rst->lost,
  };
  cruise->nmarks = ngtcp2_min(cruise->nmarks + 1, NGTCP2_CRUISE_MARKS);
}

/* cruise_mark_acked_by returns the latest mark acknowledged at ts or
   before. */
static const ngtcp2_cruise_mark *
cruise_mark_acked_by(const ngtcp2_cc_cruise *cruise, ngtcp2_tstamp ts) {
  const ngtcp2_cruise_mark *m;
  size_t i;

  for (i = 0; i < cruise->nmarks; ++i) {
    m = cruise_mark(cruise, i);
    if (m->ack_ts <= ts) {
      return m;
    }
  }

  return NULL;
}

/* cruise_mark_sent_from returns the earliest mark of a packet sent at ts
   or after. */
static const ngtcp2_cruise_mark *
cruise_mark_sent_from(const ngtcp2_cc_cruise *cruise, ngtcp2_tstamp ts) {
  const ngtcp2_cruise_mark *m;
  size_t i;

  for (i = cruise->nmarks; i > 0; --i) {
    m = cruise_mark(cruise, i - 1);
    if (m->sent_ts >= ts) {
      return m;
    }
  }

  return NULL;
}

/* ngtcp2_cruise_evidence is what a window showed: the rates its
   bytes were delivered and sent at. */
typedef struct ngtcp2_cruise_evidence {
  uint64_t ack_rate;
  uint64_t send_rate;
  int pushed;
  int carried;
} ngtcp2_cruise_evidence;

/* cruise_measure compares, for the bytes delivered after mark a up to
   delivered at ack_ts, the latest sent at sent_ts, how fast they were
   sent with how fast they were delivered.  It returns 0 if there is
   nothing to compare. */
static int cruise_measure(const ngtcp2_cruise_mark *a, ngtcp2_tstamp ack_ts,
                          ngtcp2_tstamp sent_ts, uint64_t delivered,
                          ngtcp2_cruise_evidence *ev) {
  uint64_t bytes;

  if (a == NULL || sent_ts <= a->sent_ts || ack_ts <= a->ack_ts ||
      delivered <= a->delivered) {
    return 0;
  }

  bytes = delivered - a->delivered;
  ev->ack_rate = cruise_rate_of(bytes, ack_ts - a->ack_ts);
  ev->send_rate = cruise_rate_of(bytes, sent_ts - a->sent_ts);
  ev->pushed = ev->send_rate / NGTCP2_CRUISE_PUSH_PCT > ev->ack_rate / 100;
  ev->carried = !ev->pushed &&
                ev->ack_rate / NGTCP2_CRUISE_CARRY_PCT >= ev->send_rate / 100;

  return 1;
}

/*
 * Time
 */

/* cruise_rtt returns the round trip a window covers: the longest RTT
   sample in this round and the last. */
static ngtcp2_duration cruise_rtt(const ngtcp2_cc_cruise *cruise,
                                  const ngtcp2_conn_stat *cstat) {
  ngtcp2_duration d = ngtcp2_max(cruise->rtt_hi[0], cruise->rtt_hi[1]);

  if (d) {
    return d;
  }

  return cstat->first_rtt_sample_ts == UINT64_MAX ? cstat->initial_rtt
                                                  : cstat->smoothed_rtt;
}

/* cruise_window returns the time a window of evidence spans: enough
   acknowledgements to see a rate in. */
static ngtcp2_duration cruise_window(const ngtcp2_cc_cruise *cruise,
                                     const ngtcp2_conn_stat *cstat) {
  if (cruise->ack_gap == 0) {
    return ngtcp2_max(cruise_rtt(cruise, cstat), NGTCP2_CRUISE_WINDOW_START);
  }

  return ngtcp2_max(NGTCP2_CRUISE_WINDOW_ACKS * cruise->ack_gap,
                    NGTCP2_CRUISE_WINDOW_MIN);
}

static void cruise_update_rtt(ngtcp2_cc_cruise *cruise,
                              const ngtcp2_cc_ack *ack, ngtcp2_tstamp ts) {
  if (ack->pkt_delivered >= cruise->round_end_delivered &&
      cruise->rst->delivered > cruise->round_end_delivered) {
    cruise->rtt_hi[1] = cruise->rtt_hi[0];
    cruise->rtt_hi[0] = 0;
    cruise->round_end_delivered = cruise->rst->delivered;
  }

  /* An outage is no gap between acknowledgements. */
  if (cruise->last_ack_ts != UINT64_MAX && ts > cruise->last_ack_ts) {
    cruise->ack_gap =
      cruise->ack_gap
        ? (7 * cruise->ack_gap +
           ngtcp2_min(ts - cruise->last_ack_ts, 2 * cruise->ack_gap)) /
            8
        : ts - cruise->last_ack_ts;
  }

  cruise->last_ack_ts = ts;

  if (ack->rtt == UINT64_MAX) {
    return;
  }

  cruise->last_rtt = ack->rtt;
  cruise->rtt_hi[0] = ngtcp2_max(cruise->rtt_hi[0], ack->rtt);

  if (cruise->base_win_ts == UINT64_MAX ||
      ts >= cruise->base_win_ts + NGTCP2_CRUISE_BASE_WIN) {
    cruise->base_win[1] = cruise->base_win[0];
    cruise->base_win[0] = ack->rtt;
    cruise->base_win_ts = ts;
  } else {
    cruise->base_win[0] = ngtcp2_min(cruise->base_win[0], ack->rtt);
  }

  cruise->base_rtt = ngtcp2_min(cruise->base_win[0], cruise->base_win[1]);

  if (ack->rtt < cruise->base_rtt + NGTCP2_CRUISE_BUSY_QUEUE) {
    cruise->busy_ts = UINT64_MAX;
  } else if (cruise->busy_ts == UINT64_MAX) {
    cruise->busy_ts = ts;
  }
}

/*
 * Capacity
 */

static ngtcp2_duration cruise_hold(const ngtcp2_cc_cruise *cruise,
                                   const ngtcp2_conn_stat *cstat) {
  return ngtcp2_max(NGTCP2_CRUISE_HOLD_RTTS * cruise_rtt(cruise, cstat),
                    NGTCP2_CRUISE_HOLD_MIN);
}

/* cruise_prove notes that the path proved rate at ts.  The rate is the
   most proven in this hold time and the last; a hold time without
   proof keeps what the last proved. */
static void cruise_prove(ngtcp2_cc_cruise *cruise,
                         const ngtcp2_conn_stat *cstat, uint64_t rate,
                         ngtcp2_tstamp ts) {
  if (ts >= cruise->hold_ts + cruise_hold(cruise, cstat)) {
    if (cruise->proven[0]) {
      cruise->proven[1] = cruise->proven[0];
      cruise->proven[0] = 0;
    }

    cruise->hold_ts = ts;
  }

  cruise->proven[0] = ngtcp2_max(cruise->proven[0], rate);
  cruise->cap = ngtcp2_max(cruise->proven[0], cruise->proven[1]);
}

/* cruise_queue returns the queue at the bottleneck: what the ledger says,
   but no more than the latest RTT sample shows. */
static uint64_t cruise_queue(const ngtcp2_cc_cruise *cruise, ngtcp2_tstamp ts) {
  uint64_t q = cruise_ledger_queue(&cruise->ledger, cruise->cap, ts);

  if (cruise->base_rtt != UINT64_MAX && cruise->last_rtt) {
    q = ngtcp2_min(
      q, cruise->last_rtt > cruise->base_rtt
           ? cruise_bytes_in(cruise->cap, cruise->last_rtt - cruise->base_rtt)
           : 0);
  }

  return q;
}

uint64_t ngtcp2_cc_cruise_queue(const ngtcp2_cc_cruise *cruise,
                                ngtcp2_tstamp ts) {
  return cruise_queue(cruise, ts);
}

static uint64_t cruise_queue_target(const ngtcp2_cc_cruise *cruise,
                                    const ngtcp2_conn_stat *cstat) {
  return cruise_bytes_in(cruise->cap, NGTCP2_CRUISE_QUEUE_TARGET) +
         4 * cstat->max_tx_udp_payload_size;
}

/*
 * Pacing and the window
 */

/* cruise_seek_advance grows seek's rate to ts: it doubles every round
   trip, as compounding ln(2) of itself per round trip does. */
static void cruise_seek_advance(ngtcp2_cc_cruise *cruise,
                                const ngtcp2_conn_stat *cstat,
                                ngtcp2_tstamp ts) {
  ngtcp2_duration period, dt;
  ngtcp2_tstamp end;

  if (cruise->phase != NGTCP2_CRUISE_PHASE_SEEK ||
      cruise->seek_ts == UINT64_MAX || ts <= cruise->seek_rate_ts) {
    return;
  }

  /* It grows while acknowledgements say how the path takes it. */
  period = ngtcp2_max(cruise_rtt(cruise, cstat), NGTCP2_CRUISE_WINDOW_MIN);
  end = cruise->last_ack_ts == UINT64_MAX
          ? cruise->seek_ts
          : ngtcp2_max(cruise->seek_ts, cruise->last_ack_ts);
  end = ngtcp2_min(ts, end + period);
  dt = end > cruise->seek_rate_ts ? end - cruise->seek_rate_ts : 0;
  cruise->seek_rate_ts = ts;

  for (; dt >= period / 8; dt -= period / 8) {
    cruise->seek_rate += cruise->seek_rate * 87 / 1000;
    if (cruise->seek_rate >= NGTCP2_CRUISE_MAX_RATE) {
      cruise->seek_rate = NGTCP2_CRUISE_MAX_RATE;
      return;
    }
  }

  cruise->seek_rate += cruise->seek_rate * dt * 693 / 1000 / period;
  cruise->seek_rate = ngtcp2_min(cruise->seek_rate, NGTCP2_CRUISE_MAX_RATE);
}

static int cruise_train_sending(const ngtcp2_cc_cruise *cruise) {
  return cruise->train == NGTCP2_CRUISE_TRAIN_ARMED ||
         cruise->train == NGTCP2_CRUISE_TRAIN_SENDING;
}

/* cruise_set sets the pacing rate, cwnd and send quantum for ts. */
static void cruise_set(ngtcp2_cc_cruise *cruise, ngtcp2_conn_stat *cstat,
                       ngtcp2_tstamp ts) {
  size_t mtu = cstat->max_tx_udp_payload_size;
  ngtcp2_duration rtt = cruise_rtt(cruise, cstat);
  uint64_t rate, top, cwnd, q, target, drain, floor;
  size_t quantum;

  switch (cruise->phase) {
  case NGTCP2_CRUISE_PHASE_SEEK:
    rate = cruise->seek_rate;
    break;
  case NGTCP2_CRUISE_PHASE_LIFT:
    if (ts < cruise->lift_end_ts) {
      rate = cruise->lift_rate;
      break;
    }

    /* The lift went; its result is on the way. */
    /* fallthrough */
  default:
    /* Paced at the rate, the queue stays as it is; below it, it
       drains.  Drain what exceeds the target in a round trip. */
    rate = cruise->cap;
    q = cruise_queue(cruise, ts);
    target = cruise_queue_target(cruise, cstat);
    if (q > target) {
      drain =
        cruise_rate_of(q - target, ngtcp2_max(rtt, NGTCP2_CRUISE_WINDOW_MIN));
      floor = cruise->cap * NGTCP2_CRUISE_DRAIN_FLOOR_PCT / 100;
      rate = drain < cruise->cap - floor ? cruise->cap - drain : floor;
    }
    break;
  }

  rate = ngtcp2_max(rate, NGTCP2_CRUISE_MIN_RATE);
  rate = ngtcp2_min(rate, NGTCP2_CRUISE_MAX_RATE);
  cruise->rate = rate;

  quantum = (size_t)ngtcp2_max(ngtcp2_min(rate / 1000, 64 * 1024), 2 * mtu);

  /* Twice a round trip at the rate, and an outage. */
  top = ngtcp2_max(rate, cruise->cap);
  cwnd = 2 * cruise_bytes_in(top, rtt) +
         cruise_bytes_in(top, ngtcp2_max(rtt / 2, NGTCP2_CRUISE_OUTAGE)) +
         4 * quantum;

  if (cruise->phase == NGTCP2_CRUISE_PHASE_SEEK &&
      cruise->seek_ts != UINT64_MAX) {
    cwnd = ngtcp2_min(cwnd, cruise->seek_budget + 2 * (cruise->rst->delivered -
                                                       cruise->seek_delivered));
  }

  if (cruise_train_sending(cruise)) {
    /* The train leaves at once. */
    cstat->pacing_interval_m = 1;
    quantum = 64 * 1024;
    cwnd = ngtcp2_max(cwnd, cstat->bytes_in_flight +
                              (cruise->train_len - cruise->train_sent) * mtu +
                              ngtcp2_cc_compute_initcwnd(mtu));
  } else {
    cstat->pacing_interval_m = ngtcp2_max((NGTCP2_SECONDS << 10) / rate, 1);
  }

  cstat->cwnd = ngtcp2_max(cwnd, ngtcp2_cc_compute_initcwnd(mtu));
  cstat->send_quantum = quantum;
}

/*
 * Phases
 */

static void cruise_enter_steady(ngtcp2_cc_cruise *cruise,
                                const ngtcp2_conn_stat *cstat,
                                ngtcp2_tstamp ts) {
  cruise->phase = NGTCP2_CRUISE_PHASE_STEADY;
  cruise->lift_gain_pm = NGTCP2_CRUISE_LIFT_GAIN_PM;
  cruise->next_lift_ts = ts + 2 * cruise_window(cruise, cstat);

  ngtcp2_log_infof(cruise->cc.log, NGTCP2_LOG_EVENT_CCA, "cruise: steady at ",
                   cruise->cap, " B/s, queue=", cruise_queue(cruise, ts));
}

static void cruise_start_seek(ngtcp2_cc_cruise *cruise, ngtcp2_conn_stat *cstat,
                              ngtcp2_tstamp ts) {
  size_t mtu = cstat->max_tx_udp_payload_size;
  ngtcp2_duration rtt = cstat->smoothed_rtt;

  cruise->seek_rate = cruise_rate_of(
    ngtcp2_cc_compute_initcwnd(mtu),
    ngtcp2_max(ngtcp2_min(rtt, NGTCP2_CRUISE_IW_RTT), NGTCP2_MILLISECONDS));
  cruise->seek_ts = cruise->seek_rate_ts = cruise->seek_grow_ts = ts;
  cruise->seek_budget = cruise_bytes_in(cruise->seek_rate, rtt);
  cruise->seek_delivered = cruise->rst->delivered;
  cruise_ledger_reset(
    &cruise->ledger,
    ngtcp2_max(ngtcp2_max(rtt, NGTCP2_CRUISE_WINDOW_START) / 16,
               NGTCP2_MILLISECONDS),
    ts);

  if (rtt >= NGTCP2_CRUISE_TRAIN_RTT) {
    cruise->train = NGTCP2_CRUISE_TRAIN_ARMED;
    cruise->train_len = NGTCP2_CRUISE_TRAIN_PKTS;
  }

  ngtcp2_log_infof(cruise->cc.log, NGTCP2_LOG_EVENT_CCA, "cruise: seek from ",
                   cruise->seek_rate, " B/s, train=", cruise->train_len);
}

static void cruise_start_lift(ngtcp2_cc_cruise *cruise,
                              const ngtcp2_conn_stat *cstat, ngtcp2_tstamp ts) {
  cruise->phase = NGTCP2_CRUISE_PHASE_LIFT;
  cruise->lift_ts = ts;
  cruise->lift_end_ts = ts + cruise_window(cruise, cstat);
  cruise->lift_base = cruise->cap;
  cruise->lift_rate = cruise->cap * cruise->lift_gain_pm / 1000;

  /* A fade ends with a step back up: try for it. */
  if (cruise->recall && ts < cruise->recall_ts + NGTCP2_CRUISE_RECALL) {
    cruise->lift_rate = ngtcp2_max(cruise->lift_rate, cruise->recall);
  } else {
    cruise->recall = 0;
  }
}

/* cruise_end_lift ends a lift, with what its window showed, if ev is not
   NULL. */
static void cruise_end_lift(ngtcp2_cc_cruise *cruise,
                            const ngtcp2_conn_stat *cstat,
                            const ngtcp2_cruise_evidence *ev,
                            ngtcp2_tstamp ts) {
  ngtcp2_duration rtt = cruise_window(cruise, cstat);
  int good;

  if (ev && (ev->pushed || !cruise->rst->rs.is_app_limited)) {
    cruise_prove(
      cruise, cstat,
      ev->carried ? ngtcp2_min(ev->ack_rate, ev->send_rate) : ev->ack_rate, ts);
  }

  good =
    ev && cruise->cap / NGTCP2_CRUISE_LIFT_GOOD_PCT >= cruise->lift_base / 100;

  if (cruise->cap / NGTCP2_CRUISE_DOWN_PCT >= cruise->recall / 100) {
    cruise->recall = 0;
  }

  ngtcp2_log_infof(cruise->cc.log, NGTCP2_LOG_EVENT_CCA, "cruise: lift at ",
                   cruise->lift_rate, " B/s ", good ? "raised" : "kept",
                   " the rate to ", cruise->cap);

  if (good) {
    cruise->lift_gain_pm = ngtcp2_min(1000 + 2 * (cruise->lift_gain_pm - 1000),
                                      NGTCP2_CRUISE_LIFT_GAIN_MAX_PM);
    cruise->next_lift_ts = ts + rtt;
  } else {
    cruise->lift_gain_pm = NGTCP2_CRUISE_LIFT_GAIN_PM;
    cruise->next_lift_ts = ts + ngtcp2_max(NGTCP2_CRUISE_LIFT_WAIT_RTTS * rtt,
                                           NGTCP2_CRUISE_LIFT_WAIT_MIN);
  }

  cruise->phase = NGTCP2_CRUISE_PHASE_STEADY;
}

/* cruise_take_evidence acts on what a window of about a round trip
   showed. */
static void cruise_take_evidence(ngtcp2_cc_cruise *cruise,
                                 const ngtcp2_conn_stat *cstat,
                                 const ngtcp2_cruise_evidence *ev,
                                 ngtcp2_tstamp ts) {
  switch (cruise->phase) {
  case NGTCP2_CRUISE_PHASE_SEEK:
    if (cruise->seek_ts == UINT64_MAX) {
      return;
    }

    cruise->seek_ack_max = ngtcp2_max(cruise->seek_ack_max, ev->ack_rate);
    if (ev->ack_rate / NGTCP2_CRUISE_SEEK_GROW_PCT >=
        cruise->seek_grow_rate / 100) {
      cruise->seek_grow_rate = ev->ack_rate;
      cruise->seek_grow_ts = ts;
    }

    if (ev->pushed) {
      cruise->seek_pushed_rate =
        cruise->seek_pushed ? ngtcp2_min(cruise->seek_pushed_rate, ev->ack_rate)
                            : ev->ack_rate;
      if (++cruise->seek_pushed >= NGTCP2_CRUISE_SEEK_PUSHED) {
        cruise_prove(cruise, cstat, cruise->seek_pushed_rate, ts);
        cruise_enter_steady(cruise, cstat, ts);
      }

      return;
    }

    cruise->seek_pushed = 0;
    cruise->seek_pushed_rate = 0;

    /* Paced far faster than anything was delivered, and that no longer
       grows, the sender is held back, or the path drops the rest: it
       carries no more. */
    if (cruise->seek_rate / NGTCP2_CRUISE_SEEK_RUNAWAY > cruise->seek_ack_max &&
        ts >= cruise->seek_grow_ts + cruise_window(cruise, cstat)) {
      cruise_prove(cruise, cstat, cruise->seek_ack_max, ts);
      cruise_enter_steady(cruise, cstat, ts);
    }

    return;
  default:
    if (!ev->pushed ||
        ev->ack_rate / NGTCP2_CRUISE_DOWN_PCT >= cruise->cap / 100) {
      cruise->down_ts = UINT64_MAX;
    } else if (cruise->down_ts == UINT64_MAX) {
      cruise->down_ts = ts;
      cruise->down_rate = ev->ack_rate;
    } else {
      cruise->down_rate = ngtcp2_max(cruise->down_rate, ev->ack_rate);
      if (ts >= cruise->down_ts + cruise_window(cruise, cstat)) {
        /* The queue grew a window long: the link is slower now. */
        ngtcp2_log_infof(cruise->cc.log, NGTCP2_LOG_EVENT_CCA,
                         "cruise: stepped down from ", cruise->cap, " to ",
                         cruise->down_rate, " B/s");
        cruise->recall = ngtcp2_max(cruise->recall, cruise->cap);
        cruise->recall_ts = ts;
        cruise->proven[0] = cruise->proven[1] = cruise->cap = cruise->down_rate;
        cruise->hold_ts = ts;
        cruise->down_ts = UINT64_MAX;
        cruise->phase = NGTCP2_CRUISE_PHASE_STEADY;
        cruise->lift_gain_pm = NGTCP2_CRUISE_LIFT_GAIN_PM;
        cruise->next_lift_ts = ts + ngtcp2_max(NGTCP2_CRUISE_LIFT_WAIT_RTTS *
                                                 cruise_window(cruise, cstat),
                                               NGTCP2_CRUISE_LIFT_WAIT_MIN);
        return;
      }
    }

    /* A lift's own windows are judged as one. */
    if (cruise->phase == NGTCP2_CRUISE_PHASE_LIFT) {
      return;
    }

    /* A sender short of data shows what it had, not the path. */
    if (ev->pushed) {
      cruise_prove(cruise, cstat, ev->ack_rate, ts);
    } else if (ev->carried && !cruise->rst->rs.is_app_limited) {
      cruise_prove(cruise, cstat, ngtcp2_min(ev->ack_rate, ev->send_rate), ts);
    }

    return;
  }
}

/* cruise_check_busy corrects a rate the path cannot carry.  Paced at a
   rate over the path's, a queue grows that the ledger, which drains
   at the rate, does not see.  While a queue stands, the path is busy,
   and the bytes it took, delivered or lost, are its rate.  Losses are
   counted late; a span of windows evens that out. */
static void cruise_check_busy(ngtcp2_cc_cruise *cruise,
                              const ngtcp2_conn_stat *cstat,
                              ngtcp2_duration win, ngtcp2_tstamp ts) {
  const ngtcp2_cruise_mark *a;
  uint64_t q, rate;

  win *= NGTCP2_CRUISE_BUSY_WINDOWS;

  if (cruise->phase != NGTCP2_CRUISE_PHASE_STEADY ||
      cruise->busy_ts == UINT64_MAX || ts < win || ts < cruise->busy_ts + win ||
      cruise->last_rtt <= cruise->base_rtt) {
    return;
  }

  a = cruise_mark_acked_by(cruise, ts - win);
  if (a == NULL || a->ack_ts < cruise->busy_ts || a->ack_ts >= ts) {
    return;
  }

  q = cruise_bytes_in(cruise->cap, cruise->last_rtt - cruise->base_rtt);
  if (q <= 2 * cruise_ledger_queue(&cruise->ledger, cruise->cap, ts) +
             cruise_queue_target(cruise, cstat)) {
    return;
  }

  rate = cruise_rate_of(cruise->rst->delivered - a->delivered +
                          cruise->rst->lost - a->lost,
                        ts - a->ack_ts);
  if (rate >= cruise->cap) {
    return;
  }

  ngtcp2_log_infof(cruise->cc.log, NGTCP2_LOG_EVENT_CCA, "cruise: a queue of ",
                   q, " stood, the rate is ", rate, " B/s, not ", cruise->cap);

  /* So far below, the link stepped down. */
  if (rate / NGTCP2_CRUISE_DOWN_PCT < cruise->cap / 100) {
    cruise->recall = ngtcp2_max(cruise->recall, cruise->cap);
    cruise->recall_ts = ts;
  }

  cruise->proven[0] = cruise->proven[1] = cruise->cap = rate;
  cruise->hold_ts = ts;
}

/*
 * The train
 */

static void cruise_train_on_sent(ngtcp2_cc_cruise *cruise,
                                 const ngtcp2_cc_pkt *pkt) {
  switch (cruise->train) {
  case NGTCP2_CRUISE_TRAIN_ARMED:
    cruise->train = NGTCP2_CRUISE_TRAIN_SENDING;
    cruise->train_first_pkt_num = pkt->pkt_num;
    cruise->train_first_sent_ts = pkt->sent_ts;
    break;
  case NGTCP2_CRUISE_TRAIN_SENDING:
    break;
  default:
    return;
  }

  cruise->train_last_pkt_num = pkt->pkt_num;
  cruise->train_last_sent_ts = pkt->sent_ts;
  cruise->train_bytes += pkt->pktlen;

  if (++cruise->train_sent >= cruise->train_len) {
    cruise->train = NGTCP2_CRUISE_TRAIN_LISTENING;
  }
}

static int cruise_in_train(const ngtcp2_cc_cruise *cruise,
                           const ngtcp2_cc_pkt *pkt) {
  return pkt->pktns_id == NGTCP2_PKTNS_ID_APPLICATION &&
         (cruise->train == NGTCP2_CRUISE_TRAIN_SENDING ||
          cruise->train == NGTCP2_CRUISE_TRAIN_LISTENING) &&
         pkt->pkt_num >= cruise->train_first_pkt_num;
}

static void cruise_cc_on_pkt_acked(ngtcp2_cc *cc, ngtcp2_conn_stat *cstat,
                                   const ngtcp2_cc_pkt *pkt, ngtcp2_tstamp ts) {
  ngtcp2_cc_cruise *cruise = ngtcp2_struct_of(cc, ngtcp2_cc_cruise, cc);
  (void)cstat;

  if (!cruise_in_train(cruise, pkt)) {
    return;
  }

  if (pkt->pkt_num > cruise->train_last_pkt_num) {
    cruise->train_done = cruise->train == NGTCP2_CRUISE_TRAIN_LISTENING;
    return;
  }

  if (pkt->pkt_num == cruise->train_last_pkt_num &&
      cruise->train == NGTCP2_CRUISE_TRAIN_LISTENING) {
    cruise->train_done = 1;
  }

  /* The bytes the first acknowledgement covers are the start line. */
  if (cruise->train_ack_first_ts == UINT64_MAX) {
    cruise->train_ack_first_ts = cruise->train_ack_last_ts = ts;
    cruise->train_ack_events = 1;
    return;
  }

  if (ts == cruise->train_ack_first_ts) {
    return;
  }

  if (ts != cruise->train_ack_last_ts) {
    ++cruise->train_ack_events;
    cruise->train_ack_last_ts = ts;
  }

  cruise->train_ack_bytes += pkt->pktlen;
}

static void cruise_cc_on_pkt_lost(ngtcp2_cc *cc, ngtcp2_conn_stat *cstat,
                                  const ngtcp2_cc_pkt *pkt, ngtcp2_tstamp ts) {
  ngtcp2_cc_cruise *cruise = ngtcp2_struct_of(cc, ngtcp2_cc_cruise, cc);
  (void)cstat;
  (void)ts;

  if (cruise_in_train(cruise, pkt) &&
      pkt->pkt_num <= cruise->train_last_pkt_num) {
    cruise->train_spoilt = 1;
  }
}

/* cruise_train_check reads the bottleneck's rate off the train's
   acknowledgements once they are in. */
static void cruise_train_check(ngtcp2_cc_cruise *cruise,
                               const ngtcp2_conn_stat *cstat,
                               ngtcp2_tstamp ts) {
  uint64_t rate, send_rate;

  /* Out of data: the train is what went. */
  if (cruise->train == NGTCP2_CRUISE_TRAIN_SENDING &&
      ts > cruise->train_first_sent_ts + cruise_rtt(cruise, cstat) / 2) {
    cruise->train = NGTCP2_CRUISE_TRAIN_LISTENING;
  }

  if (cruise->train != NGTCP2_CRUISE_TRAIN_LISTENING ||
      (!cruise->train_done && ts <= cruise->train_last_sent_ts +
                                      2 * cruise_rtt(cruise, cstat) +
                                      500 * NGTCP2_MILLISECONDS)) {
    return;
  }

  cruise->train = NGTCP2_CRUISE_TRAIN_NONE;

  if (cruise->train_spoilt ||
      cruise->train_ack_events < NGTCP2_CRUISE_TRAIN_ACKS ||
      cruise->train_ack_last_ts <= cruise->train_ack_first_ts ||
      cruise->train_ack_bytes == 0) {
    ngtcp2_log_infof(cruise->cc.log, NGTCP2_LOG_EVENT_CCA, "cruise: train of ",
                     cruise->train_sent,
                     " spoilt, acks=", cruise->train_ack_events);
    return;
  }

  rate = cruise_rate_of(cruise->train_ack_bytes,
                        cruise->train_ack_last_ts - cruise->train_ack_first_ts);
  send_rate = cruise_rate_of(
    cruise->train_bytes,
    ngtcp2_max(cruise->train_last_sent_ts - cruise->train_first_sent_ts,
               NGTCP2_MICROSECONDS));

  ngtcp2_log_infof(cruise->cc.log, NGTCP2_LOG_EVENT_CCA, "cruise: train of ",
                   cruise->train_sent, " sent at ", send_rate, " B/s came at ",
                   rate, " B/s, acks=", cruise->train_ack_events);

  if (send_rate / NGTCP2_CRUISE_PUSH_PCT > rate / 100) {
    /* The bottleneck spaced it: that is its rate. */
    cruise_prove(cruise, cstat, rate, ts);
    if (cruise->phase == NGTCP2_CRUISE_PHASE_SEEK) {
      cruise_enter_steady(cruise, cstat, ts);
    }

    return;
  }

  /* The path took it as fast as it left: seek on from there. */
  if (cruise->phase == NGTCP2_CRUISE_PHASE_SEEK && rate > cruise->seek_rate) {
    cruise->seek_rate = rate;
  }
}

/*
 * Callbacks
 */

static void cruise_cc_on_ack_recv(ngtcp2_cc *cc, ngtcp2_conn_stat *cstat,
                                  const ngtcp2_cc_ack *ack, ngtcp2_tstamp ts) {
  ngtcp2_cc_cruise *cruise = ngtcp2_struct_of(cc, ngtcp2_cc_cruise, cc);
  ngtcp2_cruise_evidence ev;
  ngtcp2_duration win;
  uint64_t delivered = cruise->rst->delivered;

  cruise_update_rtt(cruise, ack, ts);
  cruise_seek_advance(cruise, cstat, ts);
  cruise_train_check(cruise, cstat, ts);

  win = cruise_window(cruise, cstat);

  if (ack->largest_pkt_sent_ts != UINT64_MAX && delivered) {
    if (ts > win && cruise_measure(cruise_mark_acked_by(cruise, ts - win), ts,
                                   ack->largest_pkt_sent_ts, delivered, &ev)) {
      cruise_take_evidence(cruise, cstat, &ev, ts);
    }

    /* A lift is judged by what it sent, once all of it is in. */
    if (cruise->phase == NGTCP2_CRUISE_PHASE_LIFT &&
        ack->largest_pkt_sent_ts >= cruise->lift_end_ts) {
      cruise_end_lift(
        cruise, cstat,
        cruise_measure(cruise_mark_sent_from(cruise, cruise->lift_ts), ts,
                       ack->largest_pkt_sent_ts, delivered, &ev)
          ? &ev
          : NULL,
        ts);
    }

    cruise_check_busy(cruise, cstat, win, ts);
    cruise_add_mark(cruise, ts, ack->largest_pkt_sent_ts, win / 16);
  }

  if (cruise->phase == NGTCP2_CRUISE_PHASE_LIFT &&
      ts > cruise->lift_end_ts + 2 * win + NGTCP2_SECONDS) {
    cruise_end_lift(cruise, cstat, NULL, ts);
  }

  if (cruise->phase == NGTCP2_CRUISE_PHASE_STEADY &&
      ts >= cruise->next_lift_ts &&
      cruise_queue(cruise, ts) <= 2 * cruise_queue_target(cruise, cstat)) {
    cruise_start_lift(cruise, cstat, ts);
  }

  cruise_set(cruise, cstat, ts);
}

static void cruise_cc_on_pkt_sent(ngtcp2_cc *cc, ngtcp2_conn_stat *cstat,
                                  const ngtcp2_cc_pkt *pkt) {
  ngtcp2_cc_cruise *cruise = ngtcp2_struct_of(cc, ngtcp2_cc_cruise, cc);
  int train = cruise_train_sending(cruise);

  if (pkt->pktns_id == NGTCP2_PKTNS_ID_APPLICATION &&
      cruise->phase == NGTCP2_CRUISE_PHASE_SEEK &&
      cruise->seek_ts == UINT64_MAX &&
      cstat->first_rtt_sample_ts != UINT64_MAX) {
    cruise_start_seek(cruise, cstat, pkt->sent_ts);
    train = -1;
  }

  cruise_ledger_add(&cruise->ledger, pkt->sent_ts, pkt->pktlen);

  if (pkt->pktns_id == NGTCP2_PKTNS_ID_APPLICATION) {
    cruise_train_on_sent(cruise, pkt);
  }

  /* Seek's rate grows with time; a train changes pacing as it
     starts and ends. */
  if (cruise->phase == NGTCP2_CRUISE_PHASE_SEEK ||
      train != cruise_train_sending(cruise)) {
    cruise_seek_advance(cruise, cstat, pkt->sent_ts);
    cruise_set(cruise, cstat, pkt->sent_ts);
  }
}

static void cruise_reset(ngtcp2_cc_cruise *cruise, ngtcp2_conn_stat *cstat) {
  ngtcp2_cc cc = cruise->cc;
  ngtcp2_rst *rst = cruise->rst;
  size_t mtu = cstat->max_tx_udp_payload_size;

  memset(cruise, 0, sizeof(*cruise));
  cruise->cc = cc;
  cruise->rst = rst;
  cruise->phase = NGTCP2_CRUISE_PHASE_SEEK;
  cruise->seek_ts = UINT64_MAX;
  cruise->seek_rate =
    2 * cruise_rate_of(ngtcp2_cc_compute_initcwnd(mtu), cstat->initial_rtt);
  cruise->last_ack_ts = UINT64_MAX;
  cruise->down_ts = UINT64_MAX;
  cruise->busy_ts = UINT64_MAX;
  cruise->train = NGTCP2_CRUISE_TRAIN_NONE;
  cruise->train_ack_first_ts = UINT64_MAX;
  cruise->next_lift_ts = UINT64_MAX;
  cruise->lift_gain_pm = NGTCP2_CRUISE_LIFT_GAIN_PM;
  cruise->base_win[0] = cruise->base_win[1] = UINT64_MAX;
  cruise->base_win_ts = UINT64_MAX;
  cruise->base_rtt = UINT64_MAX;

  cstat->cwnd = ngtcp2_cc_compute_initcwnd(mtu);
  cruise_set(cruise, cstat, 0);
}

static void cruise_cc_reset(ngtcp2_cc *cc, ngtcp2_conn_stat *cstat,
                            ngtcp2_tstamp ts) {
  ngtcp2_cc_cruise *cruise = ngtcp2_struct_of(cc, ngtcp2_cc_cruise, cc);
  (void)ts;

  cruise_reset(cruise, cstat);
}

void ngtcp2_cc_cruise_init(ngtcp2_cc_cruise *cruise, ngtcp2_log *log,
                           ngtcp2_conn_stat *cstat, ngtcp2_rst *rst) {
  cruise->cc = (ngtcp2_cc){
    .log = log,
    .on_pkt_acked = cruise_cc_on_pkt_acked,
    .on_pkt_lost = cruise_cc_on_pkt_lost,
    .on_ack_recv = cruise_cc_on_ack_recv,
    .on_pkt_sent = cruise_cc_on_pkt_sent,
    .reset = cruise_cc_reset,
  };
  cruise->rst = rst;

  cruise_reset(cruise, cstat);
}
