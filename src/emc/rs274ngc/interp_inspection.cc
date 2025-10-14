#include "interp_inspection.hh"
#include "interp_internal.hh"


double &currentX(setup_pointer s)
{
  return s->current_position[0];
}

double &currentY(setup_pointer s)
{
  return s->current_position[1];
}

double &currentZ(setup_pointer s)
{
  return s->current_position[2];
}

double & currentA(setup_pointer s)
{
  return s->current_position[3];
}

double & currentB(setup_pointer s)
{
  return s->current_position[4];
}

double & currentC(setup_pointer s)
{
  return s->current_position[5];
}

double & currentWorkOffsetX(setup_pointer s)
{
  return s->origin_offset[0];
}

double & currentWorkOffsetY(setup_pointer s)
{
  return s->origin_offset[1];
}

double &currentWorkOffsetZ(setup_pointer s)
{
  return s->origin_offset[2];
}

double & currentWorkOffsetA(setup_pointer s)
{
  return s->origin_offset[3];
}

double & currentWorkOffsetB(setup_pointer s)
{
  return s->origin_offset[4];
}

double & currentWorkOffsetC(setup_pointer s)
{
  return s->origin_offset[5];
}

double & currentAxisOffsetX(setup_pointer s)
{
  return s->offset[0];
}

double & currentAxisOffsetY(setup_pointer s)
{
  return s->offset[1];
}

double &currentAxisOffsetZ(setup_pointer s)
{
  return s->offset[2];
}

double & currentAxisOffsetA(setup_pointer s)
{
  return s->offset[3];
}

double & currentAxisOffsetB(setup_pointer s)
{
  return s->offset[4];
}

double & currentAxisOffsetC(setup_pointer s)
{
  return s->offset[5];
}

