# SPDX-License-Identifier: Apache-2.0
from teleop_zmq_gateway.camera_check import DEFAULT_CAMERA_TOPICS, missing_topics


def test_missing_topics():
    avail = {DEFAULT_CAMERA_TOPICS[0], "/other"}
    miss = missing_topics(avail, DEFAULT_CAMERA_TOPICS)
    assert miss == list(DEFAULT_CAMERA_TOPICS[1:])


def test_none_missing():
    assert missing_topics(set(DEFAULT_CAMERA_TOPICS), DEFAULT_CAMERA_TOPICS) == []
