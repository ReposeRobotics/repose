# {{project}} vulnerability and incident reporting

Art. 14 applies from 11 September 2026. A manufacturer reports actively
exploited vulnerabilities and severe incidents through the
[ENISA Single Reporting Platform](https://www.enisa.europa.eu/topics/product-security/single-reporting-platform-srp).
A public advisory does not replace this notification.

## Owners

| Role | Name | Backup |
| --- | --- | --- |
| Intake (reads `SECURITY.md` reports) | TODO(repose-cra) | TODO(repose-cra) |
| Files Art. 14 notifications | TODO(repose-cra) | TODO(repose-cra) |
| Legal contact | TODO(repose-cra) | |
| Coordinating CSIRT (main establishment) | TODO(repose-cra) | |

## Clock

Start the clock at the moment you become aware.

| Deadline | Action |
| --- | --- |
| 24 hours | Early warning, Member States affected |
| 72 hours | Notification with details, corrective measures, user guidance |
| 14 days after a fix is available | Final report for an exploited vulnerability |
| One month after the incident notification | Final report for a severe incident |

Inform affected users without undue delay with mitigations (Art. 14(8)).

## Upstream components

If the issue is in Repose or another component, report it to that
maintainer as well (Art. 13(6)). Repose:
[private advisory](https://github.com/ReposeRobotics/repose/security/advisories/new).

## Drills

Exercise a compromised signing key and an exploited dependency at least
TODO(repose-cra): frequency. Last drill: TODO(repose-cra)
