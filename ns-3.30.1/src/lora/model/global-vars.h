/* -*-  Mode: C++; c-file-style: "gnu"; indent-tabs-mode:nil; -*- */
/*
 * Copyright (c) 2018 KU Leuven
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of the GNU General Public License version 2 as
 * published by the Free Software Foundation;
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program; if not, write to the Free Software
 * Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 *
 * Author: Sonile Katungula Musonda <sonile@cbu.ac.zm>
 */

#ifndef GLOBAL_VARS_H
#define GLOBAL_VARS_H
#include<unordered_map>

using namespace std;

namespace ns3 {

	extern std::unordered_map<string, string> sensorMap;
	extern std::unordered_map<string, uint8_t> sfAlarmsMap;

} // namespace ns3

#endif /* GLOBAL_VARS_H */
