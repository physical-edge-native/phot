# Models of bursty message loss on wireless links, and what they mean for phot's loss results

Date: 2026-12-25. Issue: [#110](https://github.com/physical-edge-native/phot/issues/110). Written by an AI assistant
(Claude Code). No new measurement; no result changes.

**Status: partial.** The bibliographic data of every source below was checked against Crossref's records (DOI,
authors, venue, pages). **None of the papers' full texts could be read** from this session: the hosts serving them
were not reachable from its network. So this note states nothing about what a paper finds. Where a source is
usually cited for a finding, the note says that the citation is customary and was not checked. Finishing the note needs the
full texts (section 5).

## 1. Why this note

phot's first comparison measured message loss on the links to the robot in three ways:
- independent loss ([loss-sweep.md](../results/loss-sweep.md), issue #95);
- a two-state model of bursts, with the average loss free to vary between seeds ([bursty-loss.md](../results/bursty-loss.md), issue #98);
- the same model with the share lost held fixed ([bursty-loss-fixed.md](../results/bursty-loss-fixed.md), issue #105).

The results record says the loss models are "not fitted to a measured network". This note sets out what the model
is, what would be needed to fit it, and how far phot's loss results can be read without that.

## 2. The model phot uses (checked against phot's own code)

`phot/loss.py` draws a two-state Markov chain once per step (1/15 s):
- **The two states.** In the good state every message arrives; in the bad state every message is lost.
- **Transitions.** Good goes to bad with probability q, and bad goes to good with probability r.
- **What follows.** The mean burst length is 1/r and the average loss is p = q / (q + r). Burst lengths are geometric.
- **Values.** The design record (section "Bursty message loss") chose mean bursts of 3 and 10 steps. They bracket two hold times of phot's own set-ups: the cloud tracker deletes a track after 4 missed steps, and a kept estimate stays within the 0.5 m gate for about 12 steps. The record states that the values "are not taken from Wi-Fi measurements".
- **The fixed-loss run.** It (`fixed_lost`) instead places geometric bursts so that every link loses exactly round(p · n) steps.

This is the simplest form of the two-state model. The form usually attributed to Gilbert (1960) lets the bad state
deliver some messages. The form usually called Gilbert–Elliott, after Elliott (1963), lets both states lose messages with
their own probabilities. Neither attribution was checked against the papers (section 4).

## 3. What the results can and cannot say

These points follow from phot's own records and results, not from the sources below.

- **What the result is.** Under gal's rule, no burst setting differed from independent loss, in either sweep. This says the model, at these parameters, with 10 seeds and the discs scenario, does not separate the burst settings. It does not say that real bursty links behave like independent ones.
- **An unsourced sentence.** The design record said "real Wi-Fi loses them in bursts" with no checked source. It is now worded as an assumption with no checked source yet, the reason the bursty-loss study was run, not a finding.
- **What fitting would need.** It would need, for the link phot cares about (Wi-Fi or a low-power radio, 15 messages per second, indoors, one room):
  - a measured distribution of loss-run lengths;
  - the average loss.

  A two-state chain fits only a geometric run-length distribution. If measured runs are not geometric (for example, a few very long outages among many short ones), the model needs more states, or a different form.
- **Retransmission.** Whether the link retransmits changes what the application sees. phot's model loses a message at the application: every message counted as lost is one the robot never receives. A link layer that retransmits would turn short losses into extra delay rather than loss. This is reasoning from how such links work, not a checked source.
- **Where results could still change.** The descriptive worst-seed shifts in the bursty tables are the place to look first, if a measured run-length distribution became available. One example: at 30 % with the share fixed, S2's largest missed share over the seeds goes 0.009 → 0.012 → 0.066 from isolated losses to bursts of 10.

## 4. Sources

Bibliographic data checked against Crossref (DOI resolution through `api.crossref.org`, 2026-12-25). Content
**not checked**: the full texts were not reachable.

| Source | Checked bibliographic data | Usually cited for (not checked) |
|---|---|---|
| E. N. Gilbert, "Capacity of a Burst-Noise Channel" | Bell System Technical Journal 39(5), 1253–1265, September 1960. DOI [10.1002/j.1538-7305.1960.tb03959.x](https://doi.org/10.1002/j.1538-7305.1960.tb03959.x) | The two-state burst-noise channel |
| E. O. Elliott, "Estimates of Error Rates for Codes on Burst-Noise Channels" | Bell System Technical Journal 42(5), 1977–1997, September 1963. DOI [10.1002/j.1538-7305.1963.tb00955.x](https://doi.org/10.1002/j.1538-7305.1963.tb00955.x) | The form with losses in both states (Gilbert–Elliott) |
| A. Willig, M. Kubisch, C. Hoene, A. Wolisz, "Measurements of a wireless link in an industrial environment using an IEEE 802.11-compliant physical layer" | IEEE Transactions on Industrial Electronics 49(6), 1265–1282, December 2002. DOI [10.1109/tie.2002.804974](https://doi.org/10.1109/tie.2002.804974) | Measured error and loss runs on an 802.11 physical layer, and how well two-state models fit them |
| D. Aguayo, J. Bicket, S. Biswas, G. Judd, R. Morris, "Link-level measurements from an 802.11b mesh network" | ACM SIGCOMM 2004, 121–132. DOI [10.1145/1015467.1015482](https://doi.org/10.1145/1015467.1015482) | Loss on the links of an 802.11b mesh network, and its causes |
| K. Srinivasan, M. A. Kazandjieva, S. Agarwal, P. Levis, "The β-factor: measuring wireless link burstiness" | ACM SenSys 2008, 29–42. DOI [10.1145/1460412.1460416](https://doi.org/10.1145/1460412.1460416) | A measure of how bursty a link is, on low-power (IEEE 802.15.4) testbeds |

None of these is an indoor single-room Wi-Fi link at phot's message rate. Even read in full, they would bound the
choice of parameters rather than give them.

## 5. What is needed to finish

- **Read the full texts.** They are needed for the five sources in section 4, to check what each finds, and above all:
  - whether measured loss-run lengths are geometric;
  - what mean run lengths were found.

  This needs either the publishers' or authors' hosts reachable from the session, or copies supplied to it.
- **Then decide whether a measured run-length distribution changes phot's loss study.** If runs are much longer than 10 steps (0.67 s), a sweep with longer bursts would be its own issue, with its record written before running.
