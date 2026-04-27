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

#ifndef ALARM_TAG_H
#define ALARM_TAG_H

#include "ns3/tag.h"
#include <ostream>

namespace ns3 {

class AlarmTag : public Tag
{
public:
  AlarmTag() : m_isAlarm(false) {}
  AlarmTag(bool isAlarm) : m_isAlarm(isAlarm) {}

  static TypeId GetTypeId (void);
  virtual TypeId GetInstanceTypeId (void) const override;

  virtual uint32_t GetSerializedSize (void) const override;
  virtual void Serialize (TagBuffer i) const override;
  virtual void Deserialize (TagBuffer i) override;
  virtual void Print (std::ostream &os) const override;

  bool IsAlarm() const { return m_isAlarm; }
  void SetIsAlarm(bool b) { m_isAlarm = b; }

private:
  bool m_isAlarm;
};

} // namespace ns3

#endif // ALARM_TAG_H

