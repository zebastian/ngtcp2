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
#ifndef NGTCP2_CRUISE_H
#define NGTCP2_CRUISE_H

#ifdef HAVE_CONFIG_H
#  include <config.h>
#endif /* defined(HAVE_CONFIG_H) */

#include <ngtcp2/ngtcp2.h>

#include "ngtcp2_cc.h"

typedef struct ngtcp2_rst ngtcp2_rst;

/*
 * Cruise is a congestion controller for a link in space that one
 * flow has to itself.  It rests on these assumptions:
 *
 * 1. The bottleneck is a radio or optical link of a fixed rate behind
 *    a queue.  Its rate changes seldom, and in steps; a fade takes it
 *    away for a while, or lowers it, and gives it back.
 *
 * 2. Loss says nothing about the rate: it is noise, or a fade.
 *
 * 3. The return link may be narrow.  Acknowledgements come late,
 *    thinned and bunched, so a long RTT is no evidence of a queue in
 *    front of the bottleneck.
 *
 * 4. The sender knows what it sent and when.  The path's rate shows
 *    where that differs from what was delivered, and when.
 *
 * From these:
 *
 * - Evidence.  For the bytes delivered over a window of about a round
 *   trip, Cruise compares the time they took to send with the time
 *   they took to be delivered.  Delivered slower than sent, they met
 *   the bottleneck, which delivered them at its rate (pushed).
 *   Delivered as fast, the path carried that rate (carried).  Loss
 *   leaves the comparison alone: it takes the same bytes from both.
 *
 * - Capacity.  The rate is the most the evidence proved within a hold
 *   time of several seconds, so a fade that lowers the rate for less
 *   than that leaves it alone.  Cruise paces at it, and lets twice
 *   a round trip of it, and more for an outage, be in flight.
 *
 * - Ledger.  Cruise keeps the bytes it sent per slice of time.
 *   Replayed against the rate, the ledger is the queue those bytes
 *   built at the bottleneck, which Cruise drains by pacing below
 *   the rate, by as much as the queue holds and no more.
 *
 * - Seek.  On a path of 100 ms or more, the first flight is a train of
 *   packets sent at once, which the bottleneck spaces at its rate, as
 *   the acknowledgements show a round trip later.  Meanwhile, and on
 *   shorter paths instead, the rate doubles every round trip from that
 *   of an initial window per 25 ms, until evidence shows the rate.
 *
 * - Lift.  Every few round trips, Cruise paces faster for a round
 *   trip.  If the path carries it, the rate rises, and the next lift
 *   comes sooner and goes higher.
 *
 * - Outages.  It ignores persistent congestion, keeps pacing through
 *   an outage, and so has packets on the way when the link returns.
 */

/* NGTCP2_CRUISE_LEDGER_BINS is the number of slices of time the
   ledger keeps. */
#define NGTCP2_CRUISE_LEDGER_BINS 128

/* NGTCP2_CRUISE_MARKS is the number of acknowledgements kept to
   measure windows from. */
#define NGTCP2_CRUISE_MARKS 64

typedef enum ngtcp2_cruise_phase {
  NGTCP2_CRUISE_PHASE_SEEK,
  NGTCP2_CRUISE_PHASE_STEADY,
  NGTCP2_CRUISE_PHASE_LIFT,
} ngtcp2_cruise_phase;

typedef enum ngtcp2_cruise_train_state {
  NGTCP2_CRUISE_TRAIN_NONE,
  NGTCP2_CRUISE_TRAIN_ARMED,
  NGTCP2_CRUISE_TRAIN_SENDING,
  NGTCP2_CRUISE_TRAIN_LISTENING,
} ngtcp2_cruise_train_state;

/* ngtcp2_cruise_ledger is the bytes sent in each of the latest
   slices of time. */
typedef struct ngtcp2_cruise_ledger {
  /* bin_len is the length of a slice, 0 until the first application
     data. */
  ngtcp2_duration bin_len;
  /* head is the slice that head_ts starts, the latest. */
  size_t head;
  size_t nbins;
  ngtcp2_tstamp head_ts;
  uint64_t bytes[NGTCP2_CRUISE_LEDGER_BINS];
} ngtcp2_cruise_ledger;

/* ngtcp2_cruise_mark is what an acknowledgement at ack_ts showed:
   delivered and lost bytes in all, the latest delivered sent at
   sent_ts. */
typedef struct ngtcp2_cruise_mark {
  ngtcp2_tstamp ack_ts;
  ngtcp2_tstamp sent_ts;
  uint64_t delivered;
  uint64_t lost;
} ngtcp2_cruise_mark;

typedef struct ngtcp2_cc_cruise {
  ngtcp2_cc cc;
  ngtcp2_rst *rst;
  ngtcp2_cruise_phase phase;
  /* cap is the path's rate, the most proven in this hold time and the
     last, in bytes of UDP payload per second; 0 until proven. */
  uint64_t cap;
  uint64_t proven[2];
  ngtcp2_tstamp hold_ts;
  /* rate is the pacing rate. */
  uint64_t rate;
  /* Seek: started at seek_ts, the rate was seek_rate at
     seek_rate_ts, and doubles every round trip. */
  ngtcp2_tstamp seek_ts;
  uint64_t seek_rate;
  ngtcp2_tstamp seek_rate_ts;
  /* seek_pushed windows in a row were pushed, the least delivered in
     them seek_pushed_rate. */
  size_t seek_pushed;
  uint64_t seek_pushed_rate;
  /* seek_ack_max is the most any window delivered in seek; the
     delivered rate last grew to seek_grow_rate at seek_grow_ts. */
  uint64_t seek_ack_max;
  uint64_t seek_grow_rate;
  ngtcp2_tstamp seek_grow_ts;
  /* Seek puts no more in flight than seek_budget, and twice what was
     delivered after seek_delivered. */
  uint64_t seek_budget;
  uint64_t seek_delivered;
  /* The train: its packets, when they left, and their
     acknowledgements, the bytes after the first. */
  ngtcp2_cruise_train_state train;
  size_t train_len;
  size_t train_sent;
  int64_t train_first_pkt_num;
  int64_t train_last_pkt_num;
  ngtcp2_tstamp train_first_sent_ts;
  ngtcp2_tstamp train_last_sent_ts;
  uint64_t train_bytes;
  ngtcp2_tstamp train_ack_first_ts;
  ngtcp2_tstamp train_ack_last_ts;
  uint64_t train_ack_bytes;
  size_t train_ack_events;
  int train_done;
  int train_spoilt;
  /* Lift: it paces at lift_rate from lift_ts to lift_end_ts, from a
     cap of lift_base; the next comes at next_lift_ts, with a gain of
     lift_gain_pm thousandths. */
  ngtcp2_tstamp lift_ts;
  ngtcp2_tstamp lift_end_ts;
  ngtcp2_tstamp next_lift_ts;
  uint64_t lift_rate;
  uint64_t lift_base;
  uint64_t lift_gain_pm;
  /* RTT: base_rtt is the least sample in this window of base_win_ts
     and the last; rtt_hi the most in this round and the last;
     last_rtt the latest. */
  ngtcp2_duration base_win[2];
  ngtcp2_tstamp base_win_ts;
  ngtcp2_duration base_rtt;
  ngtcp2_duration rtt_hi[2];
  ngtcp2_duration last_rtt;
  /* ack_gap is the mean time between acknowledgements, last_ack_ts
     the latest. */
  ngtcp2_duration ack_gap;
  ngtcp2_tstamp last_ack_ts;
  /* Every RTT sample since busy_ts showed a queue. */
  ngtcp2_tstamp busy_ts;
  /* Windows pushed below the rate since down_ts, the most delivered in
     them down_rate. */
  ngtcp2_tstamp down_ts;
  uint64_t down_rate;
  /* recall is the rate before the link stepped down at recall_ts. */
  uint64_t recall;
  ngtcp2_tstamp recall_ts;
  uint64_t round_end_delivered;
  ngtcp2_cruise_mark marks[NGTCP2_CRUISE_MARKS];
  size_t marks_head;
  size_t nmarks;
  ngtcp2_cruise_ledger ledger;
} ngtcp2_cc_cruise;

void ngtcp2_cc_cruise_init(ngtcp2_cc_cruise *cruise, ngtcp2_log *log,
                           ngtcp2_conn_stat *cstat, ngtcp2_rst *rst);

/* ngtcp2_cc_cruise_queue returns the bytes the ledger says queue
   at the bottleneck at ts. */
uint64_t ngtcp2_cc_cruise_queue(const ngtcp2_cc_cruise *cruise,
                                ngtcp2_tstamp ts);

#endif /* !defined(NGTCP2_CRUISE_H) */
