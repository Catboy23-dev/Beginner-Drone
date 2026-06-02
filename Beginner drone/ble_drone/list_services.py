import asyncio
from bleak import BleakClient

ADDRESS = "FE0C6A8A-9E0A-78AA-5E7E-7A3455FF8F7D"  # your ESP32 address from scan

async def main():
    async with BleakClient(ADDRESS) as client:
        print("Connected:", client.is_connected)

        # In Bleak 1.x, services are available as a property
        services = client.services
        if services is None:
            print("No services discovered (client.services is None)")
            return

        for s in services:
            print("SERVICE:", s.uuid)
            for c in s.characteristics:
                print("  CHAR:", c.uuid, "props=", c.properties)

asyncio.run(main())
