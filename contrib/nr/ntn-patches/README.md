# NTN patches on 5G-LENA nr

The toolkit's `contrib/nr` is 5G-LENA **v5.2** (20 November 2026, on ns-3.49) with the
toolkit's NTN changes applied.

- `ntn-toolkit-on-5g-lena-v5.2.patch` is the complete, current delta: `git diff v5.2` of
  this directory against an upstream `cttc-lena/nr` checkout of tag `v5.2`. Applying it to
  a clean v5.2 checkout reproduces the shipped `contrib/nr` (checked 27 Nov 2026 against a
  fresh clone of tag v5.2: identical trees; regenerated with patch 27 and checked again on
  2 Dec 2026, same result). The copy shipped before 27 Nov missed later changes
  to `nr-rlc-um`, `nr-ue-mac` and `nr-ue-rrc` and no longer applied in reverse; it was
  regenerated from upstream.
- The 18 numbered files (`05-...` to `22-...`, `26-...` and `27-...`) are the historical
  series, one patch per change. Files 05 to 22 were first written against the earlier bases
  (v3.3.1 on ns-3.43, then v5.1 on ns-3.48); they document what each change does and why, and
  they do not apply directly to v5.2. Files 26 and 27 were written against v5.2 (27 on top of
  the toolkit tree, i.e. after the complete patch minus 27 itself). Numbers 06 and 10 were
  never used, and patches 23, 24 and 25 have no numbered file of their own: they exist
  only inside the complete patch above and are described below and in the top-level
  `CHANGELOG.md`.

Changes in the move to v5.2:

- Patch 11 (control messages ordered by type) is superseded upstream: v5.2 keeps the
  order in which the messages were produced, which removes the same run-to-run
  nondeterminism.
- Patch 23 (new): the direct-path UE combining weights are conjugated. Since ns-3.48
  (#1314) the receive side of the 3GPP channel combines with the conjugate of its
  weights, so the transmit-style direct-path weights are right for the gNB and must be
  conjugated for the UE. Without it a multi-element UE array lost array gain as the
  satellite moved (measured on a LEO pass with a 1x2 UE: 21 to 9 dB over 19 s).
- Patches 16 and 17 (PHR and BSR MAC CE reservation) now sit on v5.2's transport-block
  layout, including its STATUS-PDU admission.
- The UL HARQ fix (every NACK is visited; a process changes state only when its
  retransmission is placed) now sits on v5.2's retransmission spans and reshaping.
- Patch 26 (new, `26-nr-rlc-um-per-sdu-discard-timer.patch`): `NrRlcUm::PerSduDiscardTimer`
  applies the PDCP discardTimer per SDU as TS 38.323 clause 5.2.2.1 specifies, at every arrival
  and transmission opportunity; a partly transmitted SDU is kept. Default false keeps the v5.2
  rule (drop the arriving SDU while the head of the buffer is late). The toolkit turns it on with
  `--NtnRealStackPdcpDiscardTimerMs=<ms>`; measured under a 200 Mb/s overload with a 100 ms timer:
  delivered mean one-way delay 107.6 ms per SDU against 176.4 ms with the v5.2 rule, 63 vs 60
  Mb/s delivered (test PdcpDiscardTimerPerSduTest).
- Patch 27 (new, `27-nr-ntn-ue-uplink-timing-advance.patch`): UE uplink timing advance
  (TS 38.213 4.2, TS 38.211 4.3.1), closing audit item C1. Before it the UE counted K2 +
  K_offset from the slot in which the delayed DCI reached it and transmitted with no advance,
  so with a propagation delay on the channel its PUSCH, PUCCH and SRS reached the gNB about one
  round trip after the slot the gNB had prepared, and two UEs at different slant ranges aborted
  the run in nr-spectrum-phy ("Cannot RX SRS while receiving DATA", "Cannot RX UL CTRL while
  receiving DATA"). With `NrUePhy::NtnUplinkTimingAdvance` (default true):
  - the UE takes the one-way delay d to its serving cell from the channel's propagation delay
    model and the two mobility models (its own and that of the transmitter of the serving
    cell's downlink control, recorded by NrSpectrumPhy), recomputed for every transmission, so
    each UE uses its own slant range;
  - K2 of a UL DCI and of a RAR (Msg3) counts from the downlink slot that carried it: the slots
    the DCI spent in flight are taken off for PHY and MAC alike;
  - each PUSCH, PUCCH and SRS leaves d ahead of its slot on the UE clock, which in this model
    runs on the gNB time base, i.e. N_TA * Tc = 2d ahead of the UE's downlink frame. The start
    is placed on the nanosecond grid so the arrival is exact (the gNB checks simultaneous
    receptions to the nanosecond); a transmission that cannot be placed exactly because the
    delay stepped by one resolution unit is skipped and counted
    (`GetUlTimingAdvanceResidualCount`); the UL CTRL of each slot is scheduled from an earlier
    slot and the slot loop skips its own copy;
  - on a TDD carrier a half-duplex UE whose advanced uplink starts while a downlink control is
    arriving transmits and gives up that PDCCH occasion (TS 38.213 11.1), counted in
    `GetDlCtrlRxDropCount`.
  With no propagation delay on the channel d is zero and every path is the v5.2 one. Not
  modeled: N_TA,offset, TA command granularity, and K_offset on the PUCCH HARQ-ACK. Test:
  `ntn-real-stack-ul-timing-advance` (two UEs at 600 and 632 km slant, zero misaligned or
  orphan receptions, offered uplink carried; with `NtnUplinkTimingAdvance=false` the same run
  aborts at 1.14 s).
