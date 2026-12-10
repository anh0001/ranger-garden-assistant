# Third-party person models

Two seated people can stand in for the handover stand-in **in illustration
videos only**. The person of the handover study is `models/person_proxy.sdf`;
no run of the study used the models below.

They are **fetched, not committed**: run

```bash
python3 src/ranger_sim/tools/fetch_person_assets.py   # then rebuild ranger_sim
```

which downloads the pinned versions listed in `tools/person_assets.yaml` into
`models/third_party/` (git-ignored), each checked against its sha256.

## Gazebo Fuel seated visitors

| Model | Owner on Fuel | Version | Author in its `model.config` | Wrapper here |
|---|---|---|---|---|
| [FemaleVisitorSit](https://app.gazebosim.org/OpenRobotics/fuel/models/FemaleVisitorSit) | OpenRobotics | 2 | Wan Yi Seow | `models/person_visitor_female/` |
| [MaleVisitorSit](https://app.gazebosim.org/OpenRobotics/fuel/models/MaleVisitorSit) | OpenRobotics | 2 | Wan Yi Seow | `models/person_visitor_male/` |

- Licence: Creative Commons Attribution 4.0 International,
  <https://creativecommons.org/licenses/by/4.0/>, as the Fuel API and the
  model page state it (read on 2026-12-10).
- Changes: none to the fetched files. The wrapper models show each mesh
  (`meshes/<name>.obj` with its textures) at a pose of their own, turned to
  face +x and raised so the seat is at 0.435 m, and leave out the collision
  mesh that the models' own `model.sdf` adds.
- A video that shows one of them credits it, for example: "Seated person:
  FemaleVisitorSit by OpenRobotics (Gazebo Fuel), CC BY 4.0."
