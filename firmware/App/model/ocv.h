/**
 * @file   ocv.h
 * @brief  Piecewise-cubic LFP open-circuit voltage lookup via binary search.
 *
 */

#ifndef OCV_H
#define OCV_H

/* ---- Public API ---------------------------------------------------------- */

/**
 * @brief  Cell open-circuit voltage at input SoC.
 *
 * @param  soc  Cell State of Charge [-] (clamped to [0, 1]).
 * @return      Cell open-circuit voltage [V].
 */
float ocv_cell(float soc);

/**
 * @brief  Pack open-circuit voltage at input SoC.
 *
 * @param  soc  Pack State of Charge [-] (clamped to [0, 1]).
 * @return      Pack open-circuit voltage [V].
 */
float ocv_pack(float soc);

#endif /* OCV_H */
