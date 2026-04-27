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

#include "alarm-tag.h"
#include "ns3/type-id.h"

namespace ns3 {

TypeId
AlarmTag::GetTypeId (void)
{
  static TypeId tid = TypeId ("ns3::AlarmTag")
    .SetParent<Tag> ()
    .AddConstructor<AlarmTag> ();
  return tid;
}

TypeId
AlarmTag::GetInstanceTypeId (void) const
{
  return GetTypeId ();
}

uint32_t
AlarmTag::GetSerializedSize (void) const
{
  return 1;
}

void
AlarmTag::Serialize (TagBuffer i) const
{
  i.WriteU8 (m_isAlarm ? 1 : 0);
}

void
AlarmTag::Deserialize (TagBuffer i)
{
  m_isAlarm = (i.ReadU8 () == 1);
}

void
AlarmTag::Print (std::ostream &os) const
{
  os << "Alarm=" << (m_isAlarm ? "true" : "false");
}

} // namespace ns3
