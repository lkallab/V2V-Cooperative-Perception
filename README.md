# V2V Cooperative Perception

Simulation-first research prototype for decentralized vehicle-to-vehicle cooperative perception. **Status: active development, initial object-level prototype (v0.1).**

## Research objective

Can nearby vehicles improve object awareness during occlusion or temporary loss of local observations by sharing timely, spatially aligned perception evidence, while maintaining independent scene models?

The current prototype consumes synthetic detections. It is not a LiDAR detector, a production driving stack, or a safety-certified system.

## Current capabilities

- Vehicle pose and timestamped detection models.
- Local-to-world and world-to-local 2D coordinate transformations.
- Local and peer observation fusion using confidence-weighted positions and known object IDs.
- Rejection of stale and future-dated observations.
- Independent vehicle-owned scene models with ownership validation.
- Scene retention, refresh, expiration and observed/retained status transitions.
- Synthetic peer-assisted object recovery demonstration.

## Prototype architecture

```mermaid
flowchart TD
    A[Vehicle A local detections] --> C[Spatial alignment and freshness checks]
    B[Vehicle B detections] --> M[Peer message with pose and timestamps]
    M --> C
    C --> F[Object-level fusion]
    F --> S[Vehicle A independent scene model]
    S --> R[Observed or retained objects]
```

The diagram shows a receiver-side processing concept. Each participating vehicle can independently maintain its own scene; the prototype does not require a central perception authority. Peer messages are supplied to the engine rather than sent over a physical V2V radio.

## Repository structure

```text
src/v2v/
  domain.py       # Vehicle, pose and perception data models
  fusion.py       # Coordinate alignment and object fusion
  perception.py   # Perception engine
  scene.py        # Scene ownership and temporal lifecycle
  __init__.py
tests/test_v2v.py
demo.py
docs/            # Existing architecture and vision notes
Design Docs/     # Research design documents
```

## Run locally

Python 3.13 is the baseline used for local validation. From the repository root:

**Windows PowerShell**

```powershell
$env:PYTHONPATH = "src"
python -m unittest discover -s tests -v
python demo.py
```

**Linux/macOS**

```bash
PYTHONPATH=src python -m unittest discover -s tests -v
PYTHONPATH=src python demo.py
```

## Demonstration

Observed local output:

```text
Local-only detected: []
Cooperative detected: ['target-1']
Cooperative target: FusedObject(object_id='target-1', x_m=30.0, y_m=2.0, confidence=0.95, source_vehicle_ids=('vehicle-B',), last_observed_at_s=10.0)
NOTE: This toy example validates message handling and transforms, not LiDAR detection.
```

The local-only receiver has no target observation; cooperation recovers the target from a peer. The confidence value is a model input/output, not a calibrated probability of detection correctness. This single synthetic example is a functional check, not a statistical performance benchmark.

## Testing

16 unit tests passed locally on November 29, 2026. Coverage includes geometry and round-trip transforms, vehicle pose updates, multiple-source fusion, stale/future observation rejection, peer recovery, scene ownership, independent scene state, refresh, retention, expiration, status transitions, and out-of-order update rejection. GitHub Actions is configured to repeat the tests and demonstration on Linux.

## Current limitations and research roadmap

- Known object IDs are used for association in the initial baseline; realistic association without privileged identities remains future work.
- Synthetic object observations and a shared 2D coordinate convention are used; raw sensor processing and localization uncertainty are not yet validated.
- Dynamic peer connectivity, communication delay/loss experiments, CARLA integration, and objective benchmark metrics are planned.
- Learned BEV feature exchange, graph neural network aggregation, selective communication and robust uncertainty handling are longer-term research directions.
- No real-world vehicle control, collision avoidance guarantees, or production V2X protocol implementation is claimed.

## Design documentation

- [Product Vision & Research Roadmap v0.1](Design%20Docs/V2V_Product_Vision_v0.1.docx)
- [Graph & Domain Model v0.1](Design%20Docs/V2V_Graph_and_Domain_Model_v0.1.docx)
- [Ultimate System Blueprint v2.0](Design%20Docs/V2V_Ultimate_System_Blueprint_v2.0.docx)
- [Architecture notes](docs/ARCHITECTURE.md)
- [Vision notes](docs/VISION.md)

The Word documents are design baselines and a conceptual end-state blueprint, not claims that every proposed capability has been implemented. The blueprint revision number is a document version, not a software release.

## Research foundations

- [V2VNet (2020)](https://arxiv.org/abs/2008.07519)
- [Where2comm (2022)](https://arxiv.org/abs/2209.12836)
- [OPV2V](https://arxiv.org/abs/2109.07644)
- [CARLA documentation](https://carla.readthedocs.io/)

These references motivate future research; their models are not implemented by the current prototype.
