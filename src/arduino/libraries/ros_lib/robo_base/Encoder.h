#ifndef _ROS_robo_base_Encoder_h
#define _ROS_robo_base_Encoder_h

#include <stdint.h>
#include <string.h>
#include <stdlib.h>
#include "ros/msg.h"

namespace robo_base
{

  class Encoder : public ros::Msg
  {
    public:
      typedef float _enc_fl_type;
      _enc_fl_type enc_fl;
      typedef float _enc_fr_type;
      _enc_fr_type enc_fr;
      typedef float _enc_bl_type;
      _enc_bl_type enc_bl;
      typedef float _enc_br_type;
      _enc_br_type enc_br;

    Encoder():
      enc_fl(0),
      enc_fr(0),
      enc_bl(0),
      enc_br(0)
    {
    }

    virtual int serialize(unsigned char *outbuffer) const override
    {
      int offset = 0;
      offset += serializeAvrFloat64(outbuffer + offset, this->enc_fl);
      offset += serializeAvrFloat64(outbuffer + offset, this->enc_fr);
      offset += serializeAvrFloat64(outbuffer + offset, this->enc_bl);
      offset += serializeAvrFloat64(outbuffer + offset, this->enc_br);
      return offset;
    }

    virtual int deserialize(unsigned char *inbuffer) override
    {
      int offset = 0;
      offset += deserializeAvrFloat64(inbuffer + offset, &(this->enc_fl));
      offset += deserializeAvrFloat64(inbuffer + offset, &(this->enc_fr));
      offset += deserializeAvrFloat64(inbuffer + offset, &(this->enc_bl));
      offset += deserializeAvrFloat64(inbuffer + offset, &(this->enc_br));
     return offset;
    }

    virtual const char * getType() override { return "robo_base/Encoder"; };
    virtual const char * getMD5() override { return "ef42ccce1bc4316c5f11debeb1249f20"; };

  };

}
#endif
