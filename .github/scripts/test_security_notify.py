import json
import unittest
from unittest.mock import patch

import security_notify as alerts


@patch("security_notify.http.client.HTTPSConnection")
class NotificationTests(unittest.TestCase):
    url = "https://discord.com/api/webhooks/123/fixture"

    def test_empty_inbox(self, connect):
        alerts.notify([], self.url, test=False)
        connect.assert_not_called()

    def test_redaction_and_receipt(self, connect):
        conn = connect.return_value
        response = conn.getresponse.return_value
        response.status = 200
        response.read.return_value = b'{"id":"123"}'
        for test in (True, False):
            alerts.notify([{"state": "triage", "summary": "private @everyone"}],
                          self.url, test=test)
            method, path, body, _ = conn.request.call_args.args
            self.assertEqual(method, "POST")
            self.assertTrue(path.endswith("?wait=true"))
            self.assertNotIn("@everyone", body)
            self.assertEqual("TEST ONLY" in body, test)
            self.assertEqual(json.loads(body)["allowed_mentions"]["parse"], [])

    def test_no_receipt(self, connect):
        connect.return_value.getresponse.return_value.status = 429
        with self.assertRaises(ValueError):
            alerts.notify([{"state": "triage"}], self.url, test=True)

    def test_api_error_never_posts(self, connect):
        connect.return_value.getresponse.return_value.status = 403
        with self.assertRaises(ValueError):
            alerts.pending_reports("fixture")
        connect.assert_called_once_with("api.github.com", timeout=20)
