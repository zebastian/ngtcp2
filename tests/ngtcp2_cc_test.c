/*
 * ngtcp2
 *
 * Copyright (c) 2023 ngtcp2 contributors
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
#include "ngtcp2_cc_test.h"

#include <stdio.h>
#include <assert.h>
#include <string.h>

#include "ngtcp2_cc.h"
#include "ngtcp2_rst.h"
#include "ngtcp2_cruise.h"
#include "ngtcp2_test_helper.h"

static const MunitTest tests[] = {
  munit_void_test(test_ngtcp2_cbrt),
  munit_void_test(test_ngtcp2_cc_cruise),
  munit_void_test(test_ngtcp2_cc_hybla),
  munit_void_test(test_ngtcp2_cc_open_loop),
  munit_test_end(),
};

const MunitSuite cc_suite = {
  .prefix = "/cc",
  .tests = tests,
};

void test_ngtcp2_cbrt(void) {
  uint64_t n;
  uint64_t i;

  for (i = 1; i <= 2642245; ++i) {
    n = i * i * i;

    assert_uint64(i, ==, ngtcp2_cbrt(n));
    assert_uint64(i - 1, ==, ngtcp2_cbrt(n - 1));
  }

  assert_uint64(2642245, ==, ngtcp2_cbrt(UINT64_MAX));
  assert_uint64(0, ==, ngtcp2_cbrt(0));
}

static void cruise_setup(ngtcp2_log *log, ngtcp2_conn_stat *cstat,
                         ngtcp2_rst *rst) {
  memset(cstat, 0, sizeof(*cstat));
  cstat->max_tx_udp_payload_size = 1200;
  cstat->cwnd = ngtcp2_cc_compute_initcwnd(1200);
  cstat->ssthresh = UINT64_MAX;
  cstat->congestion_recovery_start_ts = UINT64_MAX;
  cstat->first_rtt_sample_ts = UINT64_MAX;
  cstat->initial_rtt = NGTCP2_DEFAULT_INITIAL_RTT;
  cstat->min_rtt = UINT64_MAX;

  ngtcp2_rst_init(rst);
  ngtcp2_log_init(log, NULL, NULL, NULL, NULL, 0, NULL);
}

#define CRUISE_RING 8192

/* cruise_link is a bottleneck of rate bytes per second, delay
   each way, that loses what leaves it in [fade_from, fade_to), and a
   receiver that acknowledges every ack_every-th packet, or 25 ms
   after one. */
typedef struct cruise_link {
  ngtcp2_cc_cruise cruise;
  ngtcp2_conn_stat cstat;
  ngtcp2_rst rst;
  ngtcp2_log log;
  uint64_t rate;
  ngtcp2_duration delay;
  int64_t ack_every;
  ngtcp2_tstamp fade_from, fade_to;
  ngtcp2_tstamp t, next_send, free_ts;
  int64_t sent, arrived, acked, last_received;
  ngtcp2_tstamp ack_due;
  size_t ack_head, ack_tail;
  uint64_t received, max_queue;
  struct {
    ngtcp2_tstamp sent_ts, arrive_ts;
    uint64_t delivered;
    int lost;
  } pkts[CRUISE_RING];
  struct {
    ngtcp2_tstamp ts;
    int64_t largest;
  } acks[CRUISE_RING];
} cruise_link;

static void cruise_link_init(cruise_link *l, uint64_t rate,
                             ngtcp2_duration delay) {
  memset(l, 0, sizeof(*l));
  cruise_setup(&l->log, &l->cstat, &l->rst);
  ngtcp2_cc_cruise_init(&l->cruise, &l->log, &l->cstat, &l->rst);
  l->rate = rate;
  l->delay = delay;
  l->ack_every = 2;
  l->ack_due = UINT64_MAX;
  l->fade_from = l->fade_to = UINT64_MAX;
  l->t = l->next_send = NGTCP2_SECONDS;
  l->cstat.first_rtt_sample_ts = 0;
  l->cstat.min_rtt = l->cstat.smoothed_rtt = l->cstat.latest_rtt = 2 * delay;
}

static void cruise_link_send(cruise_link *l) {
  size_t i = (size_t)(l->sent % CRUISE_RING);
  ngtcp2_tstamp start = ngtcp2_max(l->t, l->free_ts);
  ngtcp2_cc_pkt pkt;

  l->max_queue =
    ngtcp2_max(l->max_queue, (start - l->t) * l->rate / NGTCP2_SECONDS);
  l->free_ts = start + 1200 * NGTCP2_SECONDS / l->rate;
  l->pkts[i].sent_ts = l->t;
  l->pkts[i].arrive_ts = l->free_ts + l->delay;
  l->pkts[i].delivered = l->rst.delivered;
  l->pkts[i].lost = l->free_ts >= l->fade_from && l->free_ts < l->fade_to;

  ngtcp2_cc_pkt_init(&pkt, l->sent, 1200, NGTCP2_PKTNS_ID_APPLICATION, l->t, 0,
                     0, 0);
  ++l->sent;
  l->cstat.bytes_in_flight += 1200;
  l->cruise.cc.on_pkt_sent(&l->cruise.cc, &l->cstat, &pkt);

  l->next_send = ngtcp2_max(l->next_send, l->t) +
                 ((1200 * l->cstat.pacing_interval_m) >> 10);
}

static void cruise_link_ack(cruise_link *l, int64_t largest) {
  size_t li = (size_t)(largest % CRUISE_RING), i;
  ngtcp2_cc_ack ack = {0};
  ngtcp2_cc_pkt pkt;

  for (; l->acked <= largest; ++l->acked) {
    i = (size_t)(l->acked % CRUISE_RING);
    ngtcp2_cc_pkt_init(&pkt, l->acked, 1200, NGTCP2_PKTNS_ID_APPLICATION,
                       l->pkts[i].sent_ts, 0, 0, 0);
    l->cstat.bytes_in_flight -= 1200;
    if (l->pkts[i].lost) {
      ack.bytes_lost += 1200;
      l->rst.lost += 1200;
      l->cruise.cc.on_pkt_lost(&l->cruise.cc, &l->cstat, &pkt, l->t);
    } else {
      ack.bytes_delivered += 1200;
      l->rst.delivered += 1200;
      l->cruise.cc.on_pkt_acked(&l->cruise.cc, &l->cstat, &pkt, l->t);
    }
  }

  ack.largest_pkt_sent_ts = ack.latest_acked_pkt_sent_ts = l->pkts[li].sent_ts;
  ack.pkt_delivered = l->pkts[li].delivered;
  ack.rtt = ack.latest_rtt = l->t - l->pkts[li].sent_ts;
  l->cstat.latest_rtt = ack.rtt;
  l->cstat.smoothed_rtt = (7 * l->cstat.smoothed_rtt + ack.rtt) / 8;
  l->cruise.cc.on_ack_recv(&l->cruise.cc, &l->cstat, &ack, l->t);
}

/* cruise_link_run sends as fast as cruise lets it until end. */
static void cruise_link_run(cruise_link *l, ngtcp2_tstamp end) {
  ngtcp2_tstamp tn;
  size_t i;

  for (;;) {
    tn = UINT64_MAX;
    if (l->cstat.bytes_in_flight + 1200 <= l->cstat.cwnd) {
      tn = ngtcp2_max(l->next_send, l->t);
    }
    if (l->arrived < l->sent) {
      tn = ngtcp2_min(tn, l->pkts[l->arrived % CRUISE_RING].arrive_ts);
    }
    if (l->ack_head < l->ack_tail) {
      tn = ngtcp2_min(tn, l->acks[l->ack_head % CRUISE_RING].ts);
    }
    tn = ngtcp2_min(tn, l->ack_due);
    if (tn > end) {
      l->t = end;
      return;
    }

    l->t = tn;

    for (; l->arrived < l->sent; ++l->arrived) {
      i = (size_t)(l->arrived % CRUISE_RING);
      if (l->pkts[i].arrive_ts > l->t) {
        break;
      }
      if (l->pkts[i].lost) {
        continue;
      }
      l->last_received = l->arrived;
      if (++l->received % l->ack_every) {
        l->ack_due = ngtcp2_min(l->ack_due, l->t + 25 * NGTCP2_MILLISECONDS);
        continue;
      }
      l->ack_due = l->t;
    }

    if (l->t >= l->ack_due) {
      l->acks[l->ack_tail % CRUISE_RING].ts = l->t + l->delay;
      l->acks[l->ack_tail % CRUISE_RING].largest = l->last_received;
      ++l->ack_tail;
      l->received = 0;
      l->ack_due = UINT64_MAX;
    }

    for (; l->ack_head < l->ack_tail &&
           l->acks[l->ack_head % CRUISE_RING].ts <= l->t;
         ++l->ack_head) {
      cruise_link_ack(l, l->acks[l->ack_head % CRUISE_RING].largest);
    }

    while (l->t >= l->next_send &&
           l->cstat.bytes_in_flight + 1200 <= l->cstat.cwnd) {
      cruise_link_send(l);
    }
  }
}

void test_ngtcp2_cc_cruise(void) {
  static cruise_link l;
  uint64_t delivered;

  /* Loss is no congestion signal. */
  cruise_link_init(&l, 1000000, 250 * NGTCP2_MILLISECONDS);

  assert_int(NGTCP2_CRUISE_PHASE_SEEK, ==, l.cruise.phase);
  assert_null(l.cruise.cc.congestion_event);
  assert_null(l.cruise.cc.on_persistent_congestion);

  /* A 500 ms path starts with a train, whose dispersion gives the
     rate at once, with no more queue than the train. */
  cruise_link_run(&l, 3 * NGTCP2_SECONDS);

  assert_int(NGTCP2_CRUISE_PHASE_SEEK, !=, l.cruise.phase);
  assert_uint64(950000, <=, l.cruise.cap);
  assert_uint64(1050000, >=, l.cruise.cap);
  assert_uint64(160 * 1200, >=, l.max_queue);

  /* It keeps the link busy, and the queue short. */
  delivered = l.rst.delivered;
  l.max_queue = 0;
  cruise_link_run(&l, 13 * NGTCP2_SECONDS);

  assert_uint64(9500000, <=, l.rst.delivered - delivered);
  assert_uint64(60000, >=, l.max_queue);

  /* A fade loses everything for 500 ms; the rate holds. */
  l.fade_from = l.t + NGTCP2_SECONDS;
  l.fade_to = l.fade_from + 500 * NGTCP2_MILLISECONDS;
  cruise_link_run(&l, l.fade_to + 5 * NGTCP2_SECONDS);

  assert_uint64(950000, <=, l.cruise.cap);
  assert_uint64(1050000, >=, l.cruise.cap);
  assert_uint64(0, ==, l.cruise.recall);

  /* The link steps down to a quarter: the rate follows, and the old
     one is remembered ... */
  l.rate = 250000;
  cruise_link_run(&l, l.t + 3 * NGTCP2_SECONDS);

  assert_uint64(300000, >=, l.cruise.cap);
  assert_uint64(950000, <=, l.cruise.recall);

  /* ... and tried again, once the link steps back up. */
  l.rate = 1000000;
  cruise_link_run(&l, l.t + 2500 * NGTCP2_MILLISECONDS);

  assert_uint64(900000, <=, l.cruise.cap);
  assert_uint64(0, ==, l.cruise.recall);

  /* A short path seeks; it finds the rate within 5%. */
  cruise_link_init(&l, 1000000, 10 * NGTCP2_MILLISECONDS);
  cruise_link_run(&l, 3 * NGTCP2_SECONDS);

  assert_int(NGTCP2_CRUISE_PHASE_SEEK, !=, l.cruise.phase);
  assert_uint64(950000, <=, l.cruise.cap);
  assert_uint64(1050000, >=, l.cruise.cap);

  /* An acknowledgement every 8 packets does not slow seek: it doubles
     every round trip. */
  cruise_link_init(&l, 12500000, 15 * NGTCP2_MILLISECONDS);
  l.ack_every = 8;
  cruise_link_run(&l, l.t + 300 * NGTCP2_MILLISECONDS);

  assert_int(NGTCP2_CRUISE_PHASE_SEEK, !=, l.cruise.phase);
  assert_uint64(11250000, <=, l.cruise.cap);
}

static void hybla_setup(ngtcp2_cc_hybla *hybla, ngtcp2_log *log,
                        ngtcp2_conn_stat *cstat) {
  memset(cstat, 0, sizeof(*cstat));
  cstat->max_tx_udp_payload_size = 1200;
  cstat->cwnd = ngtcp2_cc_compute_initcwnd(1200);
  cstat->ssthresh = UINT64_MAX;
  cstat->congestion_recovery_start_ts = UINT64_MAX;
  cstat->first_rtt_sample_ts = UINT64_MAX;

  ngtcp2_log_init(log, NULL, NULL, NULL, NULL, 0, NULL);
  ngtcp2_cc_hybla_init(hybla, log, cstat);
}

static void hybla_ack(ngtcp2_cc_hybla *hybla, ngtcp2_conn_stat *cstat,
                      ngtcp2_tstamp sent_ts) {
  ngtcp2_cc_pkt pkt;

  ngtcp2_cc_pkt_init(&pkt, 0, 1200, NGTCP2_PKTNS_ID_APPLICATION, sent_ts, 0, 0,
                     0);
  hybla->cc.on_pkt_acked(&hybla->cc, cstat, &pkt, 0);
}

void test_ngtcp2_cc_hybla(void) {
  ngtcp2_cc_hybla hybla;
  ngtcp2_log log;
  ngtcp2_conn_stat cstat;
  ngtcp2_cc_ack ack = {0};
  uint64_t cwnd;
  size_t i;

  /* Without an RTT sample, rho is 1: Reno's slow start. */
  hybla_setup(&hybla, &log, &cstat);
  cwnd = cstat.cwnd;
  hybla_ack(&hybla, &cstat, 0);

  assert_uint64(8, ==, hybla.rho_3ls);
  assert_uint64(cwnd + 1200, ==, cstat.cwnd);

  /* At 100ms, rho is 4: 2^4 - 1 bytes per byte acknowledged. */
  cstat.first_rtt_sample_ts = 0;
  cstat.min_rtt = 100 * NGTCP2_MILLISECONDS;
  cwnd = cstat.cwnd;
  hybla_ack(&hybla, &cstat, 0);

  assert_uint64(4 << 3, ==, hybla.rho_3ls);
  assert_uint64(cwnd + 15 * 1200, ==, cstat.cwnd);

  /* rho follows the smallest RTT sample: 37.5ms is rho 1.5, and
     2^1.5 - 1 is 234/128 with the table's precision. */
  cstat.min_rtt = 37500 * NGTCP2_MICROSECONDS;
  cwnd = cstat.cwnd;
  hybla_ack(&hybla, &cstat, 0);

  assert_uint64(12, ==, hybla.rho_3ls);
  assert_uint64(cwnd + 1200 * 234 / 128, ==, cstat.cwnd);

  cstat.min_rtt = 100 * NGTCP2_MILLISECONDS;
  hybla_ack(&hybla, &cstat, 0);

  assert_uint64(12, ==, hybla.rho_3ls);

  /* A loss halves the window, as in Reno. */
  hybla_setup(&hybla, &log, &cstat);
  cstat.first_rtt_sample_ts = 0;
  cstat.min_rtt = 100 * NGTCP2_MILLISECONDS;
  cstat.cwnd = 240000;
  hybla.cc.congestion_event(&hybla.cc, &cstat, 0, &ack, 1);

  assert_uint64(120000, ==, cstat.cwnd);
  assert_uint64(120000, ==, cstat.ssthresh);

  /* A packet sent before the loss adds nothing. */
  hybla_ack(&hybla, &cstat, 1);

  assert_uint64(120000, ==, cstat.cwnd);

  /* Congestion avoidance adds rho^2 packets per window acknowledged:
     at 100ms, 16, where Reno adds 1. */
  for (i = 0; i < 100; ++i) {
    hybla_ack(&hybla, &cstat, 2);
  }

  assert_uint64(120000 + 16 * 1200 * 9 / 10, <, cstat.cwnd);
  assert_uint64(120000 + 16 * 1200, >=, cstat.cwnd);

  /* Persistent congestion leaves 2 packets. */
  hybla.cc.on_persistent_congestion(&hybla.cc, &cstat, 2);

  assert_uint64(2 * 1200, ==, cstat.cwnd);

  /* At 2.6s, rho is 104, and slow start adds 2^16 packets per packet
     acknowledged, up to the cap of 65535 packets. */
  hybla_setup(&hybla, &log, &cstat);
  cstat.first_rtt_sample_ts = 0;
  cstat.min_rtt = 2600 * NGTCP2_MILLISECONDS;
  hybla_ack(&hybla, &cstat, 0);

  assert_uint64(104 << 3, ==, hybla.rho_3ls);
  assert_uint64(65535 * 1200, ==, cstat.cwnd);

  /* rho stops at 1024. */
  hybla_setup(&hybla, &log, &cstat);
  cstat.first_rtt_sample_ts = 0;
  cstat.min_rtt = 60 * NGTCP2_SECONDS;
  hybla_ack(&hybla, &cstat, 0);

  assert_uint64(1024 << 3, ==, hybla.rho_3ls);

  /* A reset forgets the RTT. */
  hybla.cc.reset(&hybla.cc, &cstat, 0);

  assert_uint64(8, ==, hybla.rho_3ls);
  assert_uint64(UINT64_MAX, ==, hybla.min_rtt);
}

void test_ngtcp2_cc_open_loop(void) {
  ngtcp2_cc_open_loop ol;
  ngtcp2_log log;
  ngtcp2_conn_stat cstat;
  ngtcp2_cc_ack ack = {0};

  memset(&cstat, 0, sizeof(cstat));
  cstat.max_tx_udp_payload_size = 1200;
  cstat.first_rtt_sample_ts = UINT64_MAX;
  cstat.initial_rtt = NGTCP2_DEFAULT_INITIAL_RTT;
  ngtcp2_log_init(&log, NULL, NULL, NULL, NULL, 0, NULL);

  /* 10 Mbit/s with the headers: the payload goes out at 1200 / 1228 of
     it, and the window covers two RTTs and an outage. */
  ngtcp2_cc_open_loop_init(&ol, &log, &cstat, 1250000);

  assert_uint64((NGTCP2_SECONDS << 10) * 1228 / 1200 / 1250000, ==,
                cstat.pacing_interval_m);
  assert_size(2400, ==, cstat.send_quantum);
  assert_uint64(1250000ULL * (2 * 333 + 5000) / 1000, ==, cstat.cwnd);

  /* Loss means nothing to it. */
  assert_null(ol.cc.congestion_event);
  assert_null(ol.cc.on_persistent_congestion);
  assert_null(ol.cc.on_pkt_lost);

  /* The window follows the RTT; the rate stays. */
  cstat.first_rtt_sample_ts = 0;
  cstat.smoothed_rtt = 2600 * NGTCP2_MILLISECONDS;
  ol.cc.on_ack_recv(&ol.cc, &cstat, &ack, 0);

  assert_uint64((NGTCP2_SECONDS << 10) * 1228 / 1200 / 1250000, ==,
                cstat.pacing_interval_m);
  assert_uint64(1250000ULL * (2 * 2600 + 5000) / 1000, ==, cstat.cwnd);

  /* Without a rate, an initial window per initial RTT. */
  cstat.first_rtt_sample_ts = UINT64_MAX;
  ngtcp2_cc_open_loop_init(&ol, &log, &cstat, 0);

  assert_uint64((NGTCP2_SECONDS << 10) * 1228 / 1200 /
                  (12000 * NGTCP2_SECONDS / NGTCP2_DEFAULT_INITIAL_RTT),
                ==, cstat.pacing_interval_m);
}
