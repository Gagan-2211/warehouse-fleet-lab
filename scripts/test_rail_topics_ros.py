#!/usr/bin/env python3
"""ROS name and source-wiring regression for Phase8 rail sensor transport; no ROS node or simulation required."""
from pathlib import Path
from rclpy.validate_topic_name import validate_topic_name
from rclpy.exceptions import InvalidTopicNameException
from payload import PLACES, rail_topic
ROOT=Path(__file__).resolve().parents[1]
expected={'RCV-1D':'/rails/RCV_1D','STO-A1E':'/rails/STO_A1E','DSP-1D':'/rails/DSP_1D'}
assert set(PLACES)==set(expected) and len(set(expected.values()))==len(expected)
for p in PLACES:
    old='/rails/'+p
    try: validate_topic_name(old)
    except InvalidTopicNameException: print('negative old topic rejected:',old)
    else: raise AssertionError('original invalid control unexpectedly accepted: '+old)
    topic=rail_topic(p);assert topic==expected[p];validate_topic_name(topic);print('positive topic valid:',p,'=>',topic)
for n in ('agent.py','hub.py'):
    text=(ROOT/'scripts'/n).read_text();assert 'create_subscription(String, rail_topic(p),' in text and "f'/rails/{p}'" not in text and 'p=p' in text
cpp=(ROOT/'src/fleet_control/plugins/handler.cpp').read_text();assert "std::replace(place.begin(), place.end(), '-', '_');" in cpp and 'return "/rails/" + place;' in cpp and 'seen_[p] = node_->create_publisher<std_msgs::msg::String>(rail_topic(p), 10)' in cpp
print('PASS: all three actual ROS name controls and Python agent/hub + C++ producer wiring; no logical or physical identifiers changed')
