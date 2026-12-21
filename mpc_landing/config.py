"""Site configuration shared by the library and every script.

Defaults match the RASTIC motion-capture arena. Override them with
environment variables to run elsewhere, e.g.::

    MQTT_BROKER=localhost uv run mpc-pilot
"""

import os

MQTT_BROKER = os.environ.get("MQTT_BROKER", "rasticvm.internal")
MQTT_PORT = int(os.environ.get("MQTT_PORT", "1883"))
