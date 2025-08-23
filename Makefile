# Certificate generation wrapper Makefile

CERTS_DIR=infra/chirpstack-certificates

# Comma-separated hosts, override when calling make
MQTT_BROKER_HOSTS?=127.0.0.1,localhost
CHIRPSTACK_GATEWAY_BRIDGE_HOSTS?=127.0.0.1,localhost

# Default target: generate all certs via Docker (no local cfssl/jq required)
.PHONY: certs
certs:
	$(MAKE) -C $(CERTS_DIR) docker

.PHONY: certs-set-hosts
certs-set-hosts:
	$(MAKE) -C $(CERTS_DIR) set-hosts MQTT_BROKER_HOSTS=$(MQTT_BROKER_HOSTS) CHIRPSTACK_GATEWAY_BRIDGE_HOSTS=$(CHIRPSTACK_GATEWAY_BRIDGE_HOSTS)

.PHONY: certs-clean
certs-clean:
	$(MAKE) -C $(CERTS_DIR) clean

# Convenience one-liners
.PHONY: certs-all
certs-all: certs-set-hosts certs

# Copy certs to expected runtime locations (example paths)
# Adjust these paths to your deployment layout
.PHONY: certs-install
certs-install:
	install -d runtime/certs/chirpstack runtime/certs/gateway-bridge runtime/certs/mosquitto
	install -m 0644 $(CERTS_DIR)/certs/ca/ca.pem runtime/certs/chirpstack/ca.pem
	install -m 0600 $(CERTS_DIR)/certs/ca/ca-key.pem runtime/certs/chirpstack/ca-key.pem
	install -m 0644 $(CERTS_DIR)/certs/chirpstack-gateway-bridge/basicstation/basicstation.pem runtime/certs/gateway-bridge/basicstation.pem
	install -m 0600 $(CERTS_DIR)/certs/chirpstack-gateway-bridge/basicstation/basicstation-key.pem runtime/certs/gateway-bridge/basicstation-key.pem
	install -m 0644 $(CERTS_DIR)/certs/ca/ca.pem runtime/certs/gateway-bridge/ca.pem
	install -m 0644 $(CERTS_DIR)/certs/mqtt-broker/mqtt-broker.pem runtime/certs/mosquitto/mqtt-broker.pem
	install -m 0600 $(CERTS_DIR)/certs/mqtt-broker/mqtt-broker-key.pem runtime/certs/mosquitto/mqtt-broker-key.pem
	install -m 0644 $(CERTS_DIR)/certs/ca/ca.pem runtime/certs/mosquitto/ca.pem