# Security incident response

The intake maintainer starts a restricted [case record](vulnerability-management.md)
immediately and pages the publisher and backup. Record the earliest awareness
time in UTC, preserve original evidence and hashes, restrict access, and log
each action. Pause affected publication, isolate compromised automation,
revoke exposed credentials and coordinate safe mitigations with operators.
For signing compromise use the [key recovery procedure](updates.md).

## Reporting decision

Identify the responsible entity, distribution, affected countries and role.
For an in-scope manufacturer, Article 14 reporting applies since 11 September
2026. Assess both triggers independently. Look for reliable evidence of
unauthorized malicious exploitation, or a severe incident affecting product
security, including potential harm to availability, integrity, authenticity
or confidentiality of important functions or malicious code execution.
A dependency match alone does not establish exploitation.

The publisher owns filing and must arrange a backup with platform access.
Escalate uncertain scope immediately to legal counsel. Record the decision
and grounds even when no filing is required. Assess steward duties separately
under Article 24(3) from 11 December 2027. Check other applicable obligations.

## Manufacturer reporting clock

Notify without undue delay through the [Single Reporting Platform](https://www.enisa.europa.eu/topics/product-security/single-reporting-platform-srp).
Use the appropriate coordinating CSIRT and ENISA route. Keep receipts, submission
times and follow-up requests in the case. If unavailable, contact the coordinating
CSIRT urgently, document attempts and retry. A GitHub advisory cannot substitute
for regulatory notification.

| Latest time | Action |
| --- | --- |
| Awareness + 24 hours | Early warning with product, known affected Member States and suspected malicious activity where relevant |
| Awareness + 72 hours | Notification with available details, impact, exploitation or incident assessment, corrective measures, user guidance and sensitivity flags |
| Corrective measure available + 14 days | Final exploited vulnerability report with severity, impact, available actor information and remediation |
| Severe incident notification + one month | Final incident report with impact, likely cause, threat and mitigation. |

Inform affected users without undue delay through direct channels where
available and a coordinated advisory with actionable precautions. Review
whether wider notice is needed. Track delivery, respond to CSIRT requests,
verify containment and document corrective actions with owners and dates.

Before release and quarterly, simulate a compromised signing key and an
exploited dependency. Verify backup access, compute both clocks, draft notices
without submitting them, rehearse recovery and retain the dated results privately.

Sources include the [CRA, Articles 14, 24 and 71](https://eur-lex.europa.eu/eli/reg/2024/2847/oj/eng)
and [Commission reporting guidance](https://digital-strategy.ec.europa.eu/en/policies/cra-reporting).
