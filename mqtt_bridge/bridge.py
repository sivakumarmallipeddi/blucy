#!/usr/bin/env python3
"""
MQTT Bridge for Blucy Firmware <-> Gazebo
Monitors and logs all MQTT traffic for protocol discovery
"""

import paho.mqtt.client as mqtt
import json
import sys
from datetime import datetime
from collections import defaultdict

class MQTTBridge:
    def __init__(self, broker_host='localhost', broker_port=1883, discover=True):
        self.broker_host = broker_host
        self.broker_port = broker_port
        self.discover = discover
        self.client = mqtt.Client()
        self.topics_seen = defaultdict(lambda: {'count': 0, 'samples': []})
        
        # Set up callbacks
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message
        self.client.on_disconnect = self.on_disconnect
    
    def on_connect(self, client, userdata, flags, rc):
        """Called when connected to broker"""
        if rc == 0:
            print(f"\n✅ Connected to MQTT broker at {self.broker_host}:{self.broker_port}")
            print(f"🔍 Discovering MQTT topics...\n")
            # Subscribe to all topics
            client.subscribe("#")
        else:
            print(f"❌ Connection failed with code {rc}")
            sys.exit(1)
    
    def on_disconnect(self, client, userdata, rc):
        """Called when disconnected"""
        if rc != 0:
            print(f"\n⚠️  Unexpected disconnection: {rc}")
    
    def on_message(self, client, userdata, msg):
        """Called when message received"""
        topic = msg.topic
        payload = msg.payload.decode('utf-8', errors='ignore')
        
        # Track this topic
        self.topics_seen[topic]['count'] += 1
        
        # Store first 3 samples for analysis
        if len(self.topics_seen[topic]['samples']) < 3:
            self.topics_seen[topic]['samples'].append(payload)
        
        # Print the message
        timestamp = datetime.now().strftime("%H:%M:%S.%f")[:-3]
        
        # Truncate long payloads for display
        display_payload = payload if len(payload) < 100 else payload[:97] + "..."
        
        print(f"[{timestamp}] {topic:<40} | {display_payload}")
    
    def print_summary(self):
        """Print discovery summary"""
        print("\n" + "="*80)
        print("📊 MQTT PROTOCOL DISCOVERY SUMMARY")
        print("="*80 + "\n")
        
        if not self.topics_seen:
            print("❌ No MQTT messages received. Is firmware running?")
            return
        
        # Group topics by category
        categories = defaultdict(list)
        for topic in sorted(self.topics_seen.keys()):
            # Try to categorize by first part of topic
            parts = topic.split('/')
            if len(parts) > 1:
                category = parts[0]
            else:
                category = "other"
            categories[category].append(topic)
        
        print(f"🔍 Total Topics: {len(self.topics_seen)}\n")
        
        for category in sorted(categories.keys()):
            topics = categories[category]
            print(f"\n📌 Category: {category.upper()}")
            print("-" * 80)
            
            for topic in sorted(topics):
                data = self.topics_seen[topic]
                print(f"\n  Topic: {topic}")
                print(f"  Messages: {data['count']}")
                
                if data['samples']:
                    print(f"  Sample message(s):")
                    for i, sample in enumerate(data['samples'], 1):
                        print(f"    [{i}] {sample[:100]}")
        
        print("\n" + "="*80)
        print("💡 NEXT STEPS:")
        print("  1. Create MQTT_TOPICS.md with this topic list")
        print("  2. Test each topic to understand data format")
        print("  3. Document topic hierarchies and message types")
        print("  4. Create MQTT_PROTOCOL.md with full specification")
        print("="*80 + "\n")
    
    def run(self):
        """Connect and run discovery"""
        try:
            self.client.connect(self.broker_host, self.broker_port, keepalive=60)
            self.client.loop_start()
            
            print("🚀 MQTT Bridge started in discovery mode")
            print("📋 Listening for MQTT messages (Ctrl+C to stop)...\n")
            
            # Keep running
            while True:
                pass
        
        except KeyboardInterrupt:
            print("\n\n⏹️  Stopping MQTT Bridge...")
            self.client.loop_stop()
            self.client.disconnect()
            
            if self.discover:
                self.print_summary()
        
        except Exception as e:
            print(f"❌ Error: {e}")
            sys.exit(1)


def main():
    import argparse
    
    parser = argparse.ArgumentParser(
        description='MQTT Bridge for Blucy - Discover firmware topics'
    )
    parser.add_argument('--broker', default='localhost',
                       help='MQTT broker host (default: localhost)')
    parser.add_argument('--port', type=int, default=1883,
                       help='MQTT broker port (default: 1883)')
    parser.add_argument('--discover', action='store_true', default=True,
                       help='Run in discovery mode (default: True)')
    
    args = parser.parse_args()
    
    bridge = MQTTBridge(
        broker_host=args.broker,
        broker_port=args.port,
        discover=args.discover
    )
    bridge.run()


if __name__ == '__main__':
    main()
