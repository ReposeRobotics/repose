"""Notify maintainers without forwarding any advisory content to Discord."""

import http.client
import json
import os
import re
import sys

REPO = "ReposeRobotics/repose"
INBOX = f"https://github.com/{REPO}/security/advisories"


def pending_reports(token):
    if not token:
        raise ValueError("Missing advisory credentials")
    conn = http.client.HTTPSConnection("api.github.com", timeout=20)
    try:
        conn.request("GET", f"/repos/{REPO}/security-advisories?state=triage&per_page=1",
                     headers={"Authorization": f"Bearer {token}",
                              "User-Agent": "Repose-security-notifier"})
        response = conn.getresponse()
        if response.status != 200:
            raise ValueError("Advisory query failed")
        return json.load(response)
    finally:
        conn.close()


def notify(reports, webhook, *, test):
    if not isinstance(reports, list):
        raise ValueError("Invalid response")
    if not reports:
        return
    if reports[0]["state"] != "triage":
        raise ValueError("Unexpected report state")
    match = re.fullmatch(r"https://discord\.com(/api/webhooks/[0-9]+/[A-Za-z0-9_-]+)", webhook)
    if not match:
        raise ValueError("Invalid webhook")
    text = ("TEST ONLY — Repose security pipeline. Simulated private report. No action needed."
            if test else "Repose Security — Private report awaiting triage. Review in GitHub.")
    payload = {"content": f"{text}\n<{INBOX}>", "allowed_mentions": {"parse": []}}
    conn = http.client.HTTPSConnection("discord.com", timeout=20)
    try:
        conn.request("POST", match[1] + "?wait=true", json.dumps(payload),
                     {"Content-Type": "application/json"})
        response = conn.getresponse()
        if response.status != 200 or not json.load(response).get("id"):
            raise ValueError("No delivery receipt")
    finally:
        conn.close()


def main(mode):
    if mode == "smoke":
        reports = [{"state": "triage", "summary": "synthetic confidential data"}]
    elif mode == "check":
        reports = pending_reports(os.environ["ADVISORY_READ_TOKEN"])
    else:
        raise ValueError("Choose smoke or check")
    notify(reports, os.environ["DISCORD_SECURITY_WEBHOOK"], test=mode == "smoke")


if __name__ == "__main__":
    try:
        main(sys.argv[1])
    except Exception:
        sys.exit("Security notification failed. Check credentials and provider availability.")
