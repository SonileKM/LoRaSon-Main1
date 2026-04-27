/* -*- Mode:C++; c-file-style:"gnu"; indent-tabs-mode:nil; -*- */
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

// Implementation for ns3 Application base class.
// George F. Riley, Georgia Tech, Fall 2006

#include "lora-application.h"
#include "lora-net-device.h"
#include <ns3/mac32-address.h>
#include "ns3/log.h"
#include "ns3/node.h"
#include "ns3/nstime.h"
#include "ns3/simulator.h"
#include "ns3/uinteger.h"
#include "ns3/packet.h"
#include "ns3/socket-factory.h"
#include "ns3/socket.h"
#include "ns3/packet-socket.h"
#include "ns3/packet-socket-address.h"
#include <ns3/random-variable-stream.h>
#include <ns3/double.h>
#include <ns3/boolean.h>
#include "alarm-tag.h"

namespace ns3 {


	NS_LOG_COMPONENT_DEFINE ("LoRaApplication");

	NS_OBJECT_ENSURE_REGISTERED (LoRaApplication);

	// Application Methods

	TypeId 
		LoRaApplication::GetTypeId (void)
		{
			static TypeId tid = TypeId ("ns3::LoRaApplication")
				.SetParent<Application> ()
				.SetGroupName("LoRa")
				.AddAttribute ("InterPacketTime", "Time between each burst of data",
						TimeValue (Seconds (600.0)),
						MakeTimeAccessor (&LoRaApplication::m_interPacketTime),
						MakeTimeChecker ())
				.AddAttribute ("DataSize", "Data size of each packet",
						UintegerValue (50),
						MakeUintegerAccessor (&LoRaApplication::m_dataSize),
						MakeUintegerChecker<uint8_t> ())
				.AddAttribute ("Port", "Port number to be used",
						UintegerValue (0),
						MakeUintegerAccessor (&LoRaApplication::m_port),
						MakeUintegerChecker<uint8_t> ())
				.AddAttribute ("RandomSend","Whether we should schedule it without randomness or with randomness",
						BooleanValue (false),
						MakeBooleanAccessor (&LoRaApplication::m_random),
						MakeBooleanChecker ())
				//ADDED ON JANUARY 16 2026
				.AddAttribute ("IsAlarm","Whether this node generates alarm traffic",
  						BooleanValue (false),
  						MakeBooleanAccessor (&LoRaApplication::m_isAlarm),
  						MakeBooleanChecker ())  //END OF ADD FOR THIS ONE
				;
			return tid;
		}

	// \brief Application Constructor
	LoRaApplication::LoRaApplication()
	{
		NS_LOG_FUNCTION (this);
		m_socket = 0;
		m_isAlarm = false;	// ADDED 16TH JANUARY 2026
	}

	// \brief LoRaApplication Destructor
	LoRaApplication::~LoRaApplication()
	{
		NS_LOG_FUNCTION (this);
	}

	void
		LoRaApplication::DoDispose (void)
		{
			NS_LOG_FUNCTION (this);
			m_socket = 0;
		}

	void
		LoRaApplication::DoInitialize (void)
		{
			Application::DoInitialize ();
			m_rand = CreateObject<UniformRandomVariable>();
			m_rand->SetAttribute("Max",DoubleValue(m_interPacketTime.GetSeconds()));

			// ADDED 16TH JANUARY 2026
			// Telemetry start offset: U(0,600)
			m_firstSent = false;
  			m_startRv = CreateObject<UniformRandomVariable>();
  			m_startRv->SetAttribute("Min", DoubleValue(0.0));
  			m_startRv->SetAttribute("Max", DoubleValue(m_interPacketTime.GetSeconds()));

  			// Alarm inter-arrival: Exp(mean=600)
  			m_alarmRv = CreateObject<ExponentialRandomVariable>();
  			m_alarmRv->SetAttribute("Mean", DoubleValue(m_interPacketTime.GetSeconds()));
			
			// END OF ADD FOR THIS ITEM
		}

	void LoRaApplication::StartApplication ()
	{ 
		NS_LOG_FUNCTION (this);
		// if there is no socket, generate one
		if (m_socket == 0)
		{
			m_socket = CreateObject<PacketSocket> ();
			StaticCast<PacketSocket>(m_socket)->SetNode (m_node);
			// We bind it directly to the netdevice
			m_socket->Bind ();
			PacketSocketAddress addr;
			addr.SetSingleDevice(false);
			// The output is always the gateway
			addr.SetPhysicalAddress (Mac32Address ("00:00:00:01"));
			m_socket->Connect (addr);
			m_socket->SetRecvCallback (MakeNullCallback<void, Ptr<Socket> > ());
			m_socket->SetAllowBroadcast (false);
		}
		
		// Start sensing as a sensor

		//m_SenseEvent = Simulator::ScheduleNow (&LoRaApplication::Sense, this); OLD CODE

		// ADDED 16TH JANUARY 2026
		if (m_isAlarm)
		{
  		// Alarm node: first alarm after Exp(600)
  		Time t = Seconds(m_alarmRv->GetValue());
  		m_SenseEvent = Simulator::Schedule(t, &LoRaApplication::Sense, this);
		}
		else
		{
  		// Telemetry node: random start U(0,600)
  		Time t = Seconds(m_startRv->GetValue());
  		m_SenseEvent = Simulator::Schedule(t, &LoRaApplication::Sense, this);
		}
	}

	void LoRaApplication::StopApplication ()
	{ 
		NS_LOG_FUNCTION (this);
		// Stop sensing
		m_SenseEvent.Cancel();
	}

	void LoRaApplication::Sense (void)
	{
		NS_LOG_FUNCTION (this);
		/* OLD CODE
		// Create a sensor reading of some size ...
		Ptr<Packet> packet = Create<Packet> (m_dataSize);
		// ... and send it.
		if (m_random)
			Simulator::Schedule(Seconds(m_rand->GetValue()),&LoRaApplication::Send,this,packet);
		else
			m_socket->Send (packet,0);

		// Schedule a new event
		m_SenseEvent = Simulator::Schedule(m_interPacketTime,&LoRaApplication::Sense,this);
		*/

		// NEW CODE ADDED 16TH JANUARY 2026
		// Packet size by role
  		/*uint32_t size = m_isAlarm ? 14 : 28; 
		Ptr<Packet> packet = Create<Packet> (size); 
		// Legacy RandomSend (kept) 
		if (m_random && !m_isAlarm) 
		{ 
			Simulator::Schedule(Seconds(m_rand->GetValue()),&LoRaApplication::Send,this,packet); 
		} 
		else 
		{ 
			m_socket->Send (packet, 0); 
		} 
		// Schedule next transmission 
		if (m_isAlarm) 
		{ 
		// Next alarm: Exp(600) 
		Time next = Seconds(m_alarmRv->GetValue()); 
		m_SenseEvent = Simulator::Schedule(next, &LoRaApplication::Sense, this); 
		} 
		else { 
		// Telemetry: strictly periodic 
		m_SenseEvent = Simulator::Schedule(m_interPacketTime,&LoRaApplication::Sense,this);  */

		//UPDATED ON SAME DATE TO:
		// Create the packet with the current data size
    /*Ptr<Packet> packet = Create<Packet>(m_dataSize);

    // Send the packet immediately or schedule it with randomness
    if (m_isAlarm)
    {
        // Alarms: exponentially distributed inter-arrival
        if (!m_alarmRv)
        {
            m_alarmRv = CreateObject<ExponentialRandomVariable>();
            m_alarmRv->SetAttribute("Mean", DoubleValue(m_interPacketTime.GetSeconds()));
        }
        Simulator::Schedule(Seconds(m_alarmRv->GetValue()), &LoRaApplication::Send, this, packet);
    }
    else
    {
        // Telemetry: periodic, but first transmission can have random offset
        if (m_random && !m_startRv)
        {
            m_startRv = CreateObject<UniformRandomVariable>();
            m_startRv->SetAttribute("Max", DoubleValue(m_interPacketTime.GetSeconds()));
            Simulator::Schedule(Seconds(m_startRv->GetValue()), &LoRaApplication::Send, this, packet);
        }
        else
        {
            m_socket->Send(packet, 0);
        }
		}

    // Schedule next sensing
    if (m_isAlarm)
    {
        // Schedule the next alarm event
        m_SenseEvent = Simulator::Schedule(Seconds(m_alarmRv->GetValue()), &LoRaApplication::Sense, this);
    }
    else
    {
        // Schedule next telemetry
        m_SenseEvent = Simulator::Schedule(m_interPacketTime, &LoRaApplication::Sense, this);
    }	*/

	// FINAL UPDATED VERSION ON SAME DATE
	 // Create packet (size already set via SetDataSize)
    Ptr<Packet> packet = Create<Packet>(m_dataSize);

    if (m_isAlarm)
    {
        // =========================
        // ALARM TRAFFIC
        // Exp(mean = interPacketTime)
        // =========================
		

        m_socket->Send(packet, 0);

        Time next = Seconds(m_alarmRv->GetValue());
        m_SenseEvent = Simulator::Schedule(next,
                                           &LoRaApplication::Sense,
                                           this);
    }
    else
    {
        // =========================
        // TELEMETRY TRAFFIC
        // Periodic, first send randomized
        // =========================

        if (m_random && !m_firstSent)
        {
            // First transmission only
            Time offset = Seconds(m_startRv->GetValue());
            Simulator::Schedule(offset,
                                &LoRaApplication::Send,
                                this,
                                packet);
            m_firstSent = true;
        }
        else
        {
            m_socket->Send(packet, 0);
        }

        m_SenseEvent = Simulator::Schedule(m_interPacketTime,
                                           &LoRaApplication::Sense,
                                           this);
    }
	}
void
LoRaApplication::Send (const Ptr<Packet> packet)
{
  m_socket->Send(packet, 0);
}		// END OF ADD
}// namespace ns3


