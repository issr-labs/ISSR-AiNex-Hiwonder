# Walking policy from AiNexGym

`walk_v2_actor.npz` holds the actor weights of `checkpoints/ainex_walk_v2/model.pt` from
[AiNexGym](https://github.com/JerryPlain/AiNexGym), commit `7d9bc5e55e7fc697d624f9ede7dc1fc912f272a7`,
Apache-2.0 (see `LICENSE`).

Changed by ISSR: only the four actor layers were kept, stored as NumPy arrays; the critic was left out.
`issr_ainex/policy.py` follows the observation, gait clock and gains of AiNexGym's `env.py` and `config.py`.
