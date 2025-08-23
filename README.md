# Project setup for ChirpStack gateway TLS

This repository integrates the `chirpstack-certificates` tooling to generate a CA, MQTT broker, and ChirpStack Gateway Bridge server certificates, and configures ChirpStack to enable GUI-based client certificate generation for gateways and per-application MQTT integrations.

## Prerequisites
- Docker and Docker Compose

## Generate certificates

Set certificate hosts (adjust hostnames as needed) and generate certs using Docker:

```bash
# Set desired hosts then generate
make certs-set-hosts MQTT_BROKER_HOSTS="127.0.0.1,localhost" CHIRPSTACK_GATEWAY_BRIDGE_HOSTS="127.0.0.1,localhost"
make certs

# Or in one go
make certs-all MQTT_BROKER_HOSTS="127.0.0.1,localhost" CHIRPSTACK_GATEWAY_BRIDGE_HOSTS="127.0.0.1,localhost"
```

Certificates will be written under `infra/chirpstack-certificates/certs/`.

Optionally copy them to example runtime locations:

```bash
make certs-install
```

## Run stack (example)

This example compose file mounts the generated certificates and minimal configs:

```bash
docker compose up -d
```

- Mosquitto exposes 1883 (non-TLS) and 8883 (TLS with mTLS required)
- ChirpStack mounts `runtime/chirpstack.toml` and the CA key/cert to enable GUI-based client certificate issuance
- ChirpStack Gateway Bridge mounts Basic Station TLS certs

## Files of interest
- `Makefile`: Wrapper targets around `infra/chirpstack-certificates`
- `infra/chirpstack-certificates`: Submodule with certificate generation tooling
- `runtime/chirpstack.toml`: Enables GUI-based client certificate generation
- `runtime/chirpstack-gateway-bridge.toml`: Enables Basic Station TLS
- `runtime/mosquitto/conf.d/listeners.conf`: TLS listener and mTLS settings

## Notes
- Do not commit generated certs: see `.gitignore`
- For more information refer to the upstream repo: https://github.com/chirpstack/chirpstack-certificates
