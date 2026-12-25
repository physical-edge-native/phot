# Local message passing against global attention, for perception from devices spread in a space

Date: 2026-12-25. Issue: [#114](https://github.com/physical-edge-native/phot/issues/114). Written by an AI assistant
(Claude Code). No new measurement.

**How far each source was checked** is stated in the references (section 7):
- *full text read* means the pages and tables cited here were read in the arXiv PDF;
- *abstract checked* means only the arXiv abstract page was read.

Nothing else is claimed from a source.

## 1. The question

Two kinds of model can turn readings from devices spread in a room into what the robot needs (occupancy, obstacles,
the room's shape):
- **Local models:** each device exchanges values only with its physical neighbours. Examples are graph neural
  networks (GNNs) over a neighbour graph, message passing, and local fusion (Dyne's split solvers are a non-learned
  case).
- **Global models:** every sensor's features attend to every other's, as in a transformer over all sensors.

The question is what published work shows when the two are compared, on these measures:
- accuracy;
- computation and memory per device;
- bytes sent;
- behaviour under message loss and device failure.

The cases where local models are worse get as much weight as the cases where they are better.

## 2. Main finding: the comparison phot needs has not been found

**No source found compares, head to head, a model that exchanges values only with physical neighbours against global
attention, for sensors spread in a room or building.** The closest work is in two other settings.

- **Cooperative perception between vehicles and roadside units** (section 3). Here the "local or global" line is
  drawn differently. Most methods connect every agent in range to every other: Where2comm's Table 1 lists V2VNet,
  DiscoNet and V2X-ViT all as using a "fully connected graph" [W2C, full text]. What differs is how the receiver fuses
  what it gets: averaging, MLP-based attention, or self-attention. Fusion runs on the receiving vehicle, usually on a
  GPU. It is not spread over the senders.
- **Graph learning benchmarks** (section 4). Here message passing on a fixed graph is compared with graph
  transformers, but on molecules and image superpixels, not on sensors.

What follows is what these two settings say, and where they do not transfer to phot.

## 3. Cooperative perception (vehicles and roadside units)

**Accuracy: the attention models report the higher numbers, in comparisons run by their own authors.**
- V2X-ViT [V2X-ViT, full text, Table 1] reports 3D detection AP@0.7 on its simulated V2XSet. AP@0.7 is average
  precision at 0.7 overlap.

  | Method | Fusion | AP@0.7, perfect setting | AP@0.7, noisy setting |
  |---|---|---|---|
  | No fusion | — | 0.402 | 0.402 |
  | V2VNet | graph message passing | 0.677 | 0.493 |
  | DiscoNet | per-location attention | 0.695 | 0.541 |
  | V2X-ViT | self-attention | 0.712 | 0.614 |

  The noisy setting adds pose errors and a 100 ms delay. The baselines were trained and run by the authors of the
  attention model.
- Under pose noise and delay, the same paper reports that the other intermediate-fusion methods fall below no fusion
  after 400 ms of delay, while V2X-ViT stays 6.8 points above it [V2X-ViT, full text, section 4].
- Where2comm, which shares only sparse, confident regions, reports that it outperforms DiscoNet and V2X-ViT on OPV2V
  [W2C, abstract checked].

**Where the attention models are worse, or the evidence is weak.**
- **Who ran the baselines.** Every comparison above was run by the authors of the newer method, on their own
  implementations of the baselines.
- **Results can reverse with tuning.** In graph learning, a careful re-run found that a reported gap between message
  passing and transformers "completely vanishes after basic hyperparameter optimization" on several datasets
  [Gap, abstract checked]. Nothing similar was found for cooperative perception, so the vehicle numbers should be
  read with that caution.
- **Inference cost.** V2X-ViT reports 57 ms per frame on a Tesla V100 GPU (28 ms with one encoder layer, at lower
  accuracy) [V2X-ViT, full text, Table 4]. The lossy-communication paper notes that full attention over a feature map
  costs O((H × W) × (H × W)), and replaces it with a cheaper axial form [LC, full text, section III-C]. Neither gives
  the cost of message passing on the same hardware.

**Computation and memory per device:** **not reported** in the parts read. The fusion runs on the receiving vehicle;
the senders' own costs are not separated.

**Bytes sent.** These methods send compressed feature maps. Where2comm reports "more than 100,000×" lower
communication volume than full feature maps [W2C, abstract checked]. V2X-ViT's own compression study assumes
27 Mbps and states that "large bandwidth requirement can eliminate the advantages of cooperative perception
quickly" [V2X-ViT, full text, section 4]. None of the parts read compares a local and a global model at equal bytes.

**Message loss: both kinds collapse unless trained for it.**
- **Set-up.** In the lossy-communication study [LC, full text, Table I], parts of the shared features are replaced by
  random noise with probability p ∈ [0, 1].
- **Results, trained without loss, OPV2V's CARLA test towns, AP@0.7, ideal → lossy:**
  - no fusion: 0.602 → 0.602;
  - V2VNet (message passing): 0.712 → 0.014;
  - V2X-ViT (attention): 0.726 → 0.054;
  - CoBEVT (sparse attention): 0.836 → 0.069.
- **Reading.** Every cooperative method falls far below no fusion; the attention models do no better than message
  passing.
- **With loss in training** [LC, full text, Table II], the baselines recover but stay at or below no fusion on
  AP@0.7 (0.602):
  - V2VNet: 0.465, the same with and without loss;
  - V2X-ViT: 0.599;
  - CoBEVT: 0.582.

  Only the authors' method, which adds a repair network and attention, rises above no fusion, to 0.705
  [LC, full text, Table III].
- **How this differs from phot's loss.** Here a lost value is replaced with noise. In phot, a lost message is not
  received, and the robot keeps the last estimate.

**Device failure:** **no source in this set measures an agent dropping out.** V2X-ViT measures pose error and delay,
not failure.

## 4. Graph learning: message passing against graph transformers

**Where local models are worse.**
- Message-passing GNNs "fail to propagate messages originating from distant nodes and perform poorly when the
  prediction task depends on long-range interaction". The cause is a bottleneck that squeezes exponentially growing
  information into fixed-size vectors ("over-squashing") [Bottleneck, abstract checked].
- On the Long Range Graph Benchmark [LRGB, full text, Table 4], Peptides-func test AP is:
  - GCN, which aggregates local features: 0.593;
  - GatedGCN: 0.586;
  - a transformer with positional encodings: 0.633;
  - SAN: 0.638.

  The same paper's abstract adds that message-passing GNNs "often fare better in several existing graph benchmarks"
  [LRGB, abstract].

**Where the gap shrinks.** The re-run cited above [Gap, abstract checked] finds that the gap is overestimated because
of poor hyperparameter choices, and that on several datasets it vanishes.

**Robustness.** GNNs with suitable filters are proven stable to small changes in the graph [Stability, abstract
checked]. This is a result about small perturbations of the topology, not about a device and its edges disappearing.

**Decentralised robots.** GNN policies that use only local communication perform close to a centralised expert in
multi-robot path planning [GNN-MRPP, abstract checked]. A message-aware attention variant performs stably under
different bandwidth limits [MAGAT, abstract checked]. These are planning tasks, not perception.

## 5. What this means for phot

- **No settled answer to transfer.** The published comparisons favour attention for accuracy, but they are run by
  the attention models' authors, on vehicle-scale data with GPUs at the receiver. In graph learning, the same kind
  of gap was shown to shrink with tuning.
- **Long-range dependencies.** These are where local models are expected to be worse. In a room, an obstacle seen by
  a device far from the robot matters to the robot only when it is near. Whether phot's tasks need long-range
  interaction is an open question, not a result.
- **Message loss.** In the one study found, loss without loss-aware training broke both kinds of model, and with
  it neither baseline beat no fusion on AP@0.7. So loss does not, from this evidence, favour either kind.
- **Measures the literature does not report.** Computation and memory per device, bytes per device, and failure of a
  device were not reported in the parts read. These are the measures phot already counts.

## 6. What phot's first comparison could add after 2027-02-21

phot's first comparison already contains a non-learned instance of each kind:
- **Local:** S2 runs Dyne's shape solver split into regions that exchange rays only with neighbouring regions. Its
  results are bit-for-bit the same as the unsplit run at the same delay L.
- **Central:** S1b and the raw-or-summary study's set-up (a) send everything to one machine.

phot has measured, for these, what the literature leaves out:
- bytes per step between devices, and to the robot (`s2-costs.md`, `map-traffic.md`, `crossover-summary.md`);
- instructions and memory per device (`s2-costs.md`);
- behaviour when a region fails (`s2-failure.md`) and when messages are lost (`loss-sweep.md`, `bursty-loss.md`,
  `bursty-loss-fixed.md`).

After 2027-02-21, and subject to pena-meta's decision on training (`decisions/2026-12-18-training-and-foundation-models.md`),
phot could add:

1. A learned local model (a GNN over the devices' neighbour graph) and a learned global model (a transformer over all
   sensors' features), trained on the same simulated room. Both would be judged with gal's rule on the same seeds,
   paths and measures as S1–S3, with the hypotheses written first.
2. The measures the literature does not report, for both models:
   - computation and memory per device;
   - bytes per device per step;
   - missed share and delay under phot's loss models (keep the last estimate);
   - a region failing.
3. A check against long range: a scenario where what matters to the robot is seen only by distant devices. This
   would test the case where local models are expected to be worse.
4. Equal-effort tuning of both models, given the re-run's finding above.

## 7. References

Checked on 2026-12-25 through arxiv.org.

- [V2X-ViT] R. Xu, H. Xiang, Z. Tu, X. Xia, M.-H. Yang, J. Ma. V2X-ViT: Vehicle-to-Everything Cooperative Perception
  with Vision Transformer. ECCV 2022. arXiv:2203.10638. *(full text read: Table 1, Table 4, section 4)*
- [LC] J. Li, R. Xu, X. Liu, J. Ma, Z. Chi, J. Ma, H. Yu. Learning for Vehicle-to-Vehicle Cooperative Perception
  under Lossy Communication. IEEE Transactions on Intelligent Vehicles (as stated on the arXiv page).
  arXiv:2212.08273. *(full text read: section III-C, the experiment set-up, Tables I–III)*
- [W2C] Y. Hu, S. Fang, Z. Lei, Y. Zhong, S. Chen. Where2comm: Communication-Efficient Collaborative Perception via
  Spatial Confidence Maps. NeurIPS 2022. arXiv:2209.12836. *(abstract checked; full text read: Table 1)*
- [LRGB] V. P. Dwivedi, L. Rampášek, M. Galkin, A. Parviz, G. Wolf, A. T. Luu, D. Beaini. Long Range Graph
  Benchmark. NeurIPS 2022 Datasets and Benchmarks. arXiv:2206.08164. *(abstract checked; full text read: Table 4)*
- [Gap] J. Tönshoff, M. Ritzert, E. Rosenbluth, M. Grohe. Where Did the Gap Go? Reassessing the Long-Range Graph
  Benchmark. arXiv:2309.00367. *(abstract checked)*
- [Bottleneck] U. Alon, E. Yahav. On the Bottleneck of Graph Neural Networks and its Practical Implications.
  ICLR 2021. arXiv:2006.05205. *(abstract checked)*
- [Stability] F. Gama, J. Bruna, A. Ribeiro. Stability Properties of Graph Neural Networks. Submitted to IEEE
  Transactions on Signal Processing (as stated on the arXiv page). arXiv:1905.04497. *(abstract checked)*
- [GNN-MRPP] Q. Li, F. Gama, A. Ribeiro, A. Prorok. Graph Neural Networks for Decentralized Multi-Robot Path
  Planning. IROS 2020. arXiv:1912.06095. *(abstract checked)*
- [MAGAT] Q. Li, W. Lin, Z. Liu, A. Prorok. Message-Aware Graph Attention Networks for Large-Scale Multi-Robot Path
  Planning. IEEE Robotics and Automation Letters (as stated on the arXiv page). arXiv:2011.13219. *(abstract checked)*
- [V2VNet] T.-H. Wang et al. V2VNet: Vehicle-to-Vehicle Communication for Joint Perception and Prediction. ECCV 2020.
  arXiv:2008.07519. *(abstract checked)*
- [DiscoNet] Y. Li, S. Ren, P. Wu, S. Chen, C. Feng, W. Zhang. Learning Distilled Collaboration Graph for Multi-Agent
  Perception. NeurIPS 2021. arXiv:2111.00643. *(abstract checked)*
- [When2com] Y.-C. Liu, J. Tian, N. Glaser, Z. Kira. When2com: Multi-Agent Perception via Communication Graph
  Grouping. CVPR 2020. arXiv:2006.00176. *(abstract checked)*
- [CoBEVT] R. Xu, Z. Tu, H. Xiang, W. Shao, B. Zhou, J. Ma. CoBEVT: Cooperative Bird's Eye View Semantic Segmentation
  with Sparse Transformers. CoRL 2022. arXiv:2207.02202. *(abstract checked)*
- [CoAlign] Y. Lu et al. Robust Collaborative 3D Object Detection in Presence of Pose Errors. ICRA 2023.
  arXiv:2211.07214. *(abstract checked)*
