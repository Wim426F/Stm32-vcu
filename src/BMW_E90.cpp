/*
 * This file is part of the ZombieVeter project.
 *
 * Copyright (C) 2020 Johannes Huebner <dev@johanneshuebner.com>
 *               2021-2022 Damien Maguire <info@evbmw.com>
 *               2025 Wim Boone <Github:Wim426F>
 *
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include <BMW_E90.h>
#include "stm32_can.h"
#include "params.h"
#include "utils.h"

#ifndef constrain
#define constrain(x, a, b) ((x) < (a) ? (a) : ((x) > (b) ? (b) : (x)))
#endif

// Const int for target RPM (e.g., 750 rpm idle)
const int TARGET_IDLE_RPM = 750;
const int FUEL_CAPACITY = 63;

static uint8_t  Gcount; //gear display counter byte
static uint8_t shiftPos=0xe1; //contains byte to display gear position on dash.default to park
static uint8_t gear_BA=0x03; //set to park as initial condition
static uint8_t mthCnt;
static uint8_t C1D00 = 0x00;  //0x1D0 counter
static uint8_t A80=0xbe;//0x0A8 first counter byte
static uint8_t A81=0x00;//0x0A8 second counter byte
static uint8_t A90=0xe9;//0x0A9 first counter byte
static uint8_t A91=0x00;//0x0A9 second counter byte
static uint8_t BA5=0x4d;//0x0BA first counter byte(byte 5)
static uint8_t BA6=0x80;//0x0BA second counter byte(byte 6)
static uint8_t AA1=0x00;//0x0AA First counter byte
static uint8_t engineLights = 0;

void BMW_E90::SetCanInterface(CanHardware* c)
{
    can = c;

    can->RegisterUserMessage(0x130);//E65 CAS
    can->RegisterUserMessage(0x2FC);//E90 Enclosure status
    can->RegisterUserMessage(0x480);//Network Management
    can->RegisterUserMessage(0x1A0);//Speed

    can->RegisterUserMessage(0x3FE);//Parking brake status
}
/////////////////////////////////////////////////////////////////////////////////////////////////////
///////Handle incomming pt can messages from the car here
////////////////////////////////////////////////////////////////////////////////////////////////////
void BMW_E90::DecodeCAN(int id, uint32_t* data)
{
    switch (id)
    {
    case 0x130:
        BMW_E90::handle130(data);
        break;

    case 0x1A0:
        BMW_E90::handle1A0(data);
        break;

    case 0x2FC:
        BMW_E90::handle2FC(data);
        break;

    case 0x480:
        BMW_E90::handle480(data);
        break;
    
    case 0xB6:
        BMW_E90::handleB6(data);
        break;
    
    case 0x3FE:
        BMW_E90::handle3FE(data);
        break;
    

    default:
        break;
    }
}

void BMW_E90::handle130(uint32_t data[2])
{
    uint8_t* bytes = (uint8_t*)data;

    if ((bytes[0] & 0x01) > 0)
    {
        terminalROn = true;
    }
    else
    {
        terminalROn = false;
    }

    if ((bytes[0] & 0x04) > 0)
    {
        terminal15On = true;
    }
    else
    {
        terminal15On = false;
    }

    if ((bytes[0] & 0x10) > 0)
    {
        terminal50On = true;
    }
    else
    {
        terminal50On = false;
    }

    if ((bytes[2] & 0x08) > 0)
    {
        StartButt = true;
    }
    else
    {
        StartButt = false;
    }
}

void BMW_E90::handle1A0(uint32_t data[2])
{
    uint8_t* bytes = (uint8_t*)data;

    float kph = (bytes[0] + uint16_t((bytes[1]&0x0F)<<8)) * 0.1;
    //Param::SetFloat(Param::Veh_Speed, kph * 0.621371f);
    Param::SetFloat(Param::Veh_Speed, kph);
}

void BMW_E90::handle2FC(uint32_t data[2])
{
    uint8_t* bytes = (uint8_t*)data;
    if (bytes[0] == 0x84)//Locked
    {
        Param::SetInt(Param::VehLockSt,1);
    }
    else if (bytes[0] == 0x81)//Unlocked
    {
        Param::SetInt(Param::VehLockSt,0);
    }

    uint8_t door_bits = bytes[1];
    Param::SetInt(Param::DriverDoorSt, (door_bits & 0x01) ? 1 : 0); // 1 = Open, 0 = Closed
    //Param::SetInt(Param::PassengerDoorSt, (door_bits & 0x04) ? 1 : 0); // bit 2
    //Param::SetInt(Param::RearLeftDoorSt, (door_bits & 0x10) ? 1 : 0); // bit 4
    //Param::SetInt(Param::RearRightDoorSt, (door_bits & 0x40) ? 1 : 0); // bit 6

    uint8_t ext_bits = bytes[2];
    //Param::SetInt(Param::TrunkSt, (ext_bits & 0x01) ? 1 : 0);
    //Param::SetInt(Param::HoodSt, (ext_bits & 0x04) ? 1 : 0);
}

void BMW_E90::handle480(uint32_t data[2])
{
    uint8_t* bytes = (uint8_t*)data;

    if (bytes[1] == 0x32)
    {
        CANWake = false;
    }
    else
    {
        CANWake = true;
    }
}

void BMW_E90::handleB6(uint32_t data[2])
{
    uint8_t* bytes = (uint8_t*)data;
    int16_t raw_torque = (bytes[1] << 8) | bytes[0];  // Little-endian signed
    float torque_demand = raw_torque * 0.03125f;  // Scale to Nm
    Param::SetFloat(Param::torqueDemand, torque_demand);  // Set for drive unit to limit
}

void BMW_E90::handle3FE(uint32_t data[2])
{
    uint8_t* bytes = (uint8_t*)data;
    bool parkingbrake_engaged = bytes[0] == 2 ? 1 : 0;
    Param::SetInt(Param::handbrk, parkingbrake_engaged);
}

void BMW_E90::Task10Ms()
{
    if(CANWake)
    {
        SendAbsDscMessages(Param::GetBool(Param::din_brake));
    }
}

void BMW_E90::Task100Ms()
{
    if(CANWake)
    {
        uint32_t data[2];

        data[0] = 0x8261; //sets max rpm on tach (temp thing)

        /////////////////this can id must be sent once at T15 on to fire up the instrument cluster/////////////////////////
        if (!this->dashInit)
        {
            for (int i = 0; i < 3; i++)
            {
                can->Send(0x332, data, 2); //Send on CAN2
            }
            this->dashInit=true;
        }

        BMW_E90::Engine_Data();
    }
}

void BMW_E90::Task200Ms()
{
    uint8_t bytes[8];

    if(CANWake)
    {
        // 0x1D2 gear-position display (Steptronic/EGS) - disabled: this car is a manual with no
        // PRND cluster display, the frame never appeared in original logs, and gear selection is
        // handled by the shifter class (F30_Lever) via Param::dir, not here. Remove once confirmed.
        /*
        //update shiftPos over CAN
        int selectedDir = Param::GetInt(Param::dir);

        if (selectedDir == 0)
        {
            //neutral/park
            this->gear = PARK;
            gear_BA = 0x03;
            shiftPos = 0xe1;
        }
        else if (selectedDir == -1)
        {
            //reverse
            this->gear = REVERSE;
            gear_BA = 0x02;
            shiftPos = 0xd2;
        }
        else if (selectedDir == 1)
        {
            //forward
            this->gear = DRIVE;
            gear_BA = 0x08;
            shiftPos = 0x78;
        }
///////////////////////////////////////////////////////////////////////////////////////////////////
        bytes[0]=shiftPos;  //e1=P  78=D  d2=R  b4=N
        bytes[1]=0x0c;
        bytes[2]=0x8f;
        bytes[3]=Gcount;
        bytes[4]=0xf0;


        can->Send(0x1D2, (uint32_t*)bytes,5); //Send on CAN2
        ///////////////////////////
        //Byte 3 is a counter running from 0D through to ED and then back to 0D///
        //////////////////////////////////////////////

        Gcount=Gcount+0x10;
        if (Gcount==0xED)
        {
            Gcount=0x0D;
        }
        */

        //ERROR lights over CAN////////
        uint8_t errorLightsParam = Param::GetInt(Param::errlights);
        if (engineLights != errorLightsParam)
        {
            bytes[0]=0x40;
            bytes[1]=0x22;
            bytes[2]=0x00;
            bytes[4]=0xFF;
            bytes[5]=0xFF;
            bytes[6]=0xFF;
            bytes[7]=0xFF;

            if (errorLightsParam == 0)
            {
                bytes[3]=0x30;
            }
            else if (errorLightsParam == 8)
            {
                bytes[3]=0x31;
            }
            engineLights = errorLightsParam;

            can->Send(0x592,bytes,8); //Send on CAN2
        }

        SetFuelGauge(Param::GetFloat(Param::SOC));
    }
}

void BMW_E90::DashOff()
{
    this->dashInit=false;
}

void BMW_E90::SendAbsDscMessages(bool Brake_In)
{

//////////send abs/dsc messages////////////////////////
    uint8_t bytes[8];

    uint16_t RPM_A = 0;
    if (Ready())
    {
        //RPM_A = MAX(TARGET_IDLE_RPM, Param::GetInt(Param::speed)) * 4;

        // Tach as power meter: 2000rpm = 0kW, 6000rpm = PwrMotMax, 1000rpm = PwrRegenMax, overshoot shown down to 500rpm and up to 7000rpm
        float power_kW = Param::GetFloat(Param::power);  // negative=discharge, positive=regen
        float pwrMotMax = Param::GetFloat(Param::PwrMotMax);
        float pwrRegenMax = Param::GetFloat(Param::PwrRegenMax);
        float tachRpm = 2000.0f;
        if (power_kW < 0.0f && pwrMotMax > 0.0f)
            tachRpm = 2000.0f + (-power_kW / pwrMotMax) * 4000.0f;
        else if (power_kW > 0.0f && pwrRegenMax > 0.0f)
            tachRpm = 2000.0f - (power_kW / pwrRegenMax) * 1000.0f;
        RPM_A = (uint16_t)(constrain(tachRpm, 500.0f, 7000.0f) * 4.0f);
        bytes[1] = 0x50 | AA1;  //Counter for 0xAA Byte 0
        bytes[2] = 0x07;
        bytes[6] = 0x94;
        bytes[7] = 0x00;
    }
    else
    {
        bytes[1] = 0x30 | AA1;  //Counter for 0xAA Byte 0
        bytes[2] = 0xFE;
        bytes[6] = 0x84;
        bytes[7] = 0x00;
    }
    bytes[3] = 0x00;                // Pedal position 0-255
    bytes[4] = RPM_A & 0xff;        // lowByte(RPM_A);
    bytes[5] = RPM_A>>8 & 0xff;;    // highByte(RPM_A);


    ///Check sum math for 0x0AA///
    int16_t check_AA = (bytes[1] + bytes[2] + bytes[3] + bytes[4] + bytes[5] + bytes[6] + bytes[7] + 0xAA);
    check_AA = (check_AA / 0x100) + (check_AA & 0xff);
    check_AA = check_AA & 0xff;
    bytes[0] = check_AA;  //checksum

    can->Send(0x0AA, bytes, 8); //Send on CAN

    uint8_t a8_brake;

    if(Brake_In)
    {
        a8_brake=0x64;
    }
    else
    {
        a8_brake=0x04;
    }

    int16_t check_A8 = (A81+0x21+0xe0+0x21+0x1f+0x0f+a8_brake+0xa8);
    check_A8 = (check_A8 / 0x100)+ (check_A8 & 0xff);
    check_A8 = check_A8 & 0xff;

    bytes[0]=check_A8;  //checksum
    bytes[1]=A81; //counter byte
    bytes[2]=0x21;
    bytes[3]=0xe0;
    bytes[4]=0x21;
    bytes[5]=0x1f;
    bytes[6]=0x0f;
    bytes[7]=a8_brake;  //brake off =0x04 , brake on = 0x64.

    can->Send(0x0A8, bytes, 8); //Send on CAN

    bytes[0]=A90; //first counter byte
    bytes[1]=A91; //second counter byte
    bytes[2]=0x79;
    bytes[3]=0xdf;
    bytes[4]=0x1d;
    bytes[5]=0xc7;
    bytes[6]=0xe0;
    bytes[7]=0x21;

    can->Send(0x0A9, bytes, 8); //Send on CAN

    // 0x0BA TransmissionData (EGS)
    // this frame never appeared in original logs
    /*
    int16_t check_BA = (gear_BA+0xff+0x0f+BA6+0x0ba);
    check_BA = (check_BA / 0x100)+ (check_BA & 0xff);
    check_BA = check_BA & 0xff;

    bytes[0]=gear_BA; //was just 0x03
    bytes[1]=0xff;
    bytes[2]=0x0f;
    bytes[3]=0x00;
    bytes[4]=0x00;
    bytes[5]=check_BA; //BA5; //counter byte 5
    bytes[6]=BA6; //counter byte 6

    can->Send(0x0BA, bytes, 7); //Send on CAN2
    */

////////////////////////////////////////
////here we increment the abs/dsc msg counters

    AA1++;
    A80++;
    A81++;
    A90++;
    A91++;
    BA5++;
    BA6++;

    if (BA5==0x5C) //reload initial condition
    {
        AA1 = 0x0;  // 0x0AA second counter byte
        A80=0xbe;   // 0x0A8 first counter byte
        A81=0x00;   // 0x0A8 second counter byte
        A90=0xe9;   // 0x0A9 first counter byte
        A91=0x00;   // 0x0A9 second counter byte
        BA5=0x4d;   // 0x0BA first counter byte(byte 5)
        BA6=0x80;   // 0x0BA second counter byte(byte 6)
    }

}

void BMW_E90::Engine_Data()
{
    uint8_t bytes[8];

    // Get actual temperatures from params (in °C)
    float coolant_C = Param::GetFloat(Param::tmphs); // inverter heatsink temp as coolant temp
    float oil_C = Param::GetFloat(Param::tmpm); // motor temp as oil temp

    // Clamp and scale to raw values (0-207 for -48 to 159°C)
    uint8_t coolant_raw = (uint8_t)constrain(coolant_C + 48.0f, 0.0f, 207.0f);
    uint8_t oil_raw = (uint8_t)constrain(oil_C + 48.0f, 0.0f, 207.0f);

    uint8_t EngRun = 0x00;

    static float cumulative_uL = 0.0f;   // Cumulative fuel (microliters)
    static float regenCredit_uL = 0.0f;  // Regen credit buffer (microliters)

    if (Param::GetInt(Param::opmode) == MOD_RUN)
    {
        EngRun = 0x60;

        // Fuel emulation based on power consumption
        float full_kWh = Param::GetFloat(Param::BMS_KwhUsable);  // Usable kWh from SOC estimator
        float tank_L = FUEL_CAPACITY;    // Tank liters
        float f_kWh_per_L = (tank_L > 0.0f) ? full_kWh / tank_L : 1.0f;  // Avoid div0

        float power_kW = Param::GetFloat(Param::power);  // Power in kW (negative=discharge, positive=regen)

        const float interval_s = 0.1f;
        float interval_hours = interval_s / 3600.0f;
        float delta_uL = 0.0f;
        if (power_kW < 0.0f) {  // Discharge: consumption drains the regen credit first
            float consumption_uL = (-power_kW * interval_hours / f_kWh_per_L) * 1000000.0f;
            float covered = (regenCredit_uL < consumption_uL) ? regenCredit_uL : consumption_uL;
            regenCredit_uL -= covered;
            delta_uL = consumption_uL - covered;  // remainder drains cumulative
        } else if (power_kW > 0.0f) {  // Regen: credit accumulates
            float regen_uL = (power_kW * interval_hours / f_kWh_per_L) * 1000000.0f;
            regenCredit_uL += regen_uL;
        }

        cumulative_uL += delta_uL;
        if (cumulative_uL >= 65536.0f) {
            cumulative_uL -= 65536.0f;
        }
    }

    // KOMBI integrates the delta between frames; a drop to 0 reads as a 16-bit wrap and books up to 65 mL of fake fuel per stop
    uint16_t injected_value = (uint16_t)cumulative_uL;  // Cast to 16-bit (0-65535)
    bytes[4] = injected_value & 0xFF;         // Low byte
    bytes[5] = (injected_value >> 8) & 0xFF;  // High byte

    bytes[0] = coolant_raw;  // Coolant temp (raw)
    bytes[1] = oil_raw;      // Oil temp (raw)
    bytes[2] = EngRun | C1D00;  // Engine status + counter
    bytes[3] = 0xC3;         // Air intake press fixed

    bytes[6] = 0xCD;         // Status bits (gear lock, limp, etc.)

    // Target idle RPM byte (value = RPM / 5, clamped to 0-255)
    uint8_t target_rpm_raw = (uint8_t)constrain((float)TARGET_IDLE_RPM / 5.0f, 0.0f, 255.0f);
    bytes[7] = target_rpm_raw;

    can->Send(0x1D0, bytes, 8);  // Send on CAN

    // CAN alive counter: rolls 0-F each frame in byte 2 low nibble so the dash registers the ECU as live
    C1D00 = (C1D00 + 1) % 0x0F;
}

void BMW_E90::SetFuelGauge(float level)
{
    // SOC% to MCP4251 byte value, measured on E90 cluster (R87 = 100Ω)
    static const int fuelGaugeMap[8][2] =
    {
        {   0, 255 },
        {   2, 255 },
        {   5, 250 },
        {  10, 245 },
        {  25, 227 },
        {  50, 194 },
        {  75, 158 },
        { 100,  95 },
    };

    int byteValue = fuelGaugeMap[0][1];

    // Find which segment level falls in and linearly interpolate
    for (int i = 0; i < 7; i++)
    {
        float socLo = fuelGaugeMap[i][0];
        float socHi = fuelGaugeMap[i+1][0];
        if (level >= socLo && level <= socHi)
        {
            float byteLo = fuelGaugeMap[i][1];
            float byteHi = fuelGaugeMap[i+1][1];
            float t = (level - socLo) / (socHi - socLo); // position within segment, 0..1
            byteValue = (int)(byteLo + t * (byteHi - byteLo) + 0.5f); // +0.5 rounds to nearest
            break;
        }
    }

    Param::SetInt(Param::DigiPot1Step, byteValue);
    Param::SetInt(Param::DigiPot2Step, byteValue);
}