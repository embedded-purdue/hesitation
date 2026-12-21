
import argparse

import sys
from pathlib import Path

PYTHON_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PYTHON_DIR))

from environment_client import EnvironmentClient

def main():
    parser = argparse.ArgumentParser(
        description="Hesitation Basilisk simulation process."
    )

    parser.add_argument(
        "--publish-endpoint",
        required=True,
    )

    parser.add_argument(
        "--subscribe-endpoint",
        required=True,
    )

    args = parser.parse_args()

    client = EnvironmentClient(
        publish_endpoint=args.publish_endpoint,
        subscribe_endpoint=args.subscribe_endpoint,
    )

    try:
        client.Run()
    except KeyboardInterrupt:
        print("\n[Hesitation] Shutting down.")
        client.Stop()


if __name__ == "__main__":
    main()
