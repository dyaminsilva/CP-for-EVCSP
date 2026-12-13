Charging instances

Each folder contains the same 112 fixed route sets from the AP benchmark.
  alpha-1.0    Original energy requirements
  alpha-0.85   85% of the original requirements
  alpha-0.7    70% of the original requirements

Use C101-25 for the baseline or specify a folder, e.g., alpha-0.85/C101-25.
Only required_power changes with alpha. Each value is multiplied by alpha
and rounded to four decimal places (nearest, ties up). The solver reads
these values directly.

Each file is self-contained. Periods are numbered from 1 and last 5 minutes.

HORIZON          Number of charging periods.
CHARGERS         Number of identical chargers.
GRID_CAPACITY    Maximum combined power in any period.
MAX_ADJUSTMENTS  Maximum power changes during one vehicle's session.
POWER_LEVELS     Positive charging powers, in increasing order.
VEHICLES         Number of vehicle rows that follow.

Each vehicle row is: id  first_period  last_period  required_power
Both window endpoints are inclusive. required_power is the minimum sum of
power over occupied periods, already adjusted for the charging curve; it is
not kWh. GRID_CAPACITY and POWER_LEVELS use the same unit (1 unit = 0.6 kW).

Power values must use ordinary decimal notation with at most four decimal
places (no scientific notation).

For fixed maximum power, copy the files for the desired alpha and retain
only the largest power level (POWER_LEVELS 17.9894). Keep all other fields
unchanged, including MAX_ADJUSTMENTS 3.
