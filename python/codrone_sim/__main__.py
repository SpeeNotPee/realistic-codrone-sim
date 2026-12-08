"""lets `python -m codrone_sim ...` work same as the codrone-sim command."""

import sys

from codrone_sim.cli import main

sys.exit(main())
