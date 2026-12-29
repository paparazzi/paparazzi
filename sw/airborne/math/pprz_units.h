/*
 * Copyright (C) 2026 Freek van Tienen
 *
 * This file is part of paparazzi.
 *
 * paparazzi is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation; either version 2, or (at your option)
 * any later version.
 *
 * paparazzi is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with paparazzi; see the file COPYING.  If not, see
 * <http://www.gnu.org/licenses/>.
 */

/**
 * @file math/pprz_units.h
 * @brief Conversion factors for non-SI units
 */

#ifndef PPRZ_UNITS_H
#define PPRZ_UNITS_H

/** international foot in m */
#define PPRZ_UNITS_M_OF_FT 0.3048
/** nautical mile in m */
#define PPRZ_UNITS_M_OF_NM 1852.0
/** knot in m/s */
#define PPRZ_UNITS_MPS_OF_KNOT (PPRZ_UNITS_M_OF_NM / 3600.0)

/** Convert feet to meters */
#define MetersOfFeet(_f) ((_f) * PPRZ_UNITS_M_OF_FT)
/** Convert meters to feet */
#define FeetOfMeters(_m) ((_m) / PPRZ_UNITS_M_OF_FT)
/** Convert knots to m/s */
#define MpsOfKnots(_k) ((_k) * PPRZ_UNITS_MPS_OF_KNOT)
/** Convert m/s to knots */
#define KnotsOfMps(_v) ((_v) / PPRZ_UNITS_MPS_OF_KNOT)

#endif /* PPRZ_UNITS_H */
