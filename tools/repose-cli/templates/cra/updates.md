# {{project}} security updates

Annex I Part II(2), (7) and (8): fix vulnerabilities without delay, distribute
updates securely, free of charge, with an advisory that tells users what to do.

## Producing a fix

1. Reproduce, add a regression test and have a second person review the fix.
2. Update dependencies (`cargo update -p <crate>`, or the fixed Repose release)
   and rerun `cargo audit`, `cargo test` and `repose audit --strict`.
3. Re-sign the deployment bundle with a bumped version:
   `repose bundle sign --from-project . --bump`.
4. Release owner: TODO(repose-cra)

## Delivering a fix

- Distribution channel: TODO(repose-cra)
- How integrity is protected in transit: signed `deployment/` bundle verified
  on the host against the pinned root key; older bundle versions are rejected
- Automatic updates and how to opt out (Annex I Part I(2)(c)): TODO(repose-cra)
- Advisory channel and template: TODO(repose-cra)
- Separation of security fixes from feature changes where feasible: TODO(repose-cra)

## Applying a fix (instructions for users)

TODO(repose-cra): steps an operator follows, including verification, staged
rollout, and how to keep a known-good recovery build.

## Key compromise

Stop signing, revoke the affected key with `repose trust rotate --revoke`,
bump the trust-store version, re-sign verified artifacts and notify users.
For a root compromise, provision a new root through a separate trusted channel.
Responsible: TODO(repose-cra)
