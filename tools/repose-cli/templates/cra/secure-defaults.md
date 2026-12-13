# {{project}} secure defaults

Annex I Part I(2)(b) requires a secure-by-default configuration and a way to
reset the product to its original state. Describe the shipped defaults, not
the possible ones.

| Area | Shipped default | How to verify |
| --- | --- | --- |
| Deployment integrity | `deployment/` is hybrid-signed (Ed25519 + ML-DSA-65) and verified against `trust/` | `repose bundle verify --root-pub <pinned root>` |
| Model integrity | TODO(repose-cra): `model_verification` value for each policy task | Inspect `copperconfig.ron` |
| Network listeners and peers | TODO(repose-cra): addresses, ports, protocols, authentication | `ss -ltnp` on the target host |
| Robot controller address | TODO(repose-cra) | `copperconfig.ron` |
| Credentials and keys | No default passwords. Root key kept offline, signing keys outside the repository | TODO(repose-cra) |
| Logging | TODO(repose-cra): Copper log location, retention, access | TODO(repose-cra) |
| Debug and remote access | TODO(repose-cra): disabled or how it is protected | TODO(repose-cra) |
| Updates | TODO(repose-cra): how users learn about and install updates | See `updates.md` |

## Attack surface

List every interface that is reachable in the shipped configuration and why
it is needed (Annex I Part I(2)(j)). TODO(repose-cra)

## Reset and decommissioning

- Return to factory state: TODO(repose-cra)
- Securely remove data, logs and keys (Annex I Part I(2)(m)): TODO(repose-cra)
