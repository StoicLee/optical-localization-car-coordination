void Normalize(float Vec[3])
{
  float norm = sqrt(Vec[0] * Vec[0] + Vec[1] * Vec[1] + Vec[2] * Vec[2]);
  Vec[0] = Vec[0] / norm;
  Vec[1] = Vec[1] / norm;
  Vec[2] = Vec[2] / norm;
}

float square(float x)
{
  return x*x;
}

void Dual_LED_Positioning(float Inc_Vec1[3], float Inc_Vec2[3], float LED_spacing, float pos_u[3], float &theta_u)
{
  float d = LED_spacing / 2;
  float rx1, ry1, rz1, rx2, ry2, rz2;
  float rx1_abs, ry1_abs, rx2_abs, ry2_abs;
  float Inc_Vec1_abs_perp[3], Inc_Vec2_abs_perp[3];
  float Inc_Vec1_perp[3], Inc_Vec2_perp[3];

//  Normalize(Inc_Vec1);
//  Normalize(Inc_Vec2);

  rx1 = Inc_Vec1[0];
  ry1 = Inc_Vec1[1];
  rz1 = Inc_Vec1[2];
  rx2 = Inc_Vec2[0];
  ry2 = Inc_Vec2[1];
  rz2 = Inc_Vec2[2];

  pos_u[0] = ((rx2 * rx2 + ry2 * ry2) * rz1 * rz1 - (rx1 * rx1 + ry1 * ry1) * rz2 * rz2) * d / (square(rz1 * rx2 - rz2 * rx1) + square(rz1 * ry2 - rz2 * ry1));
  pos_u[1] = 2 * (rx2 * ry1 - rx1 * ry2) * rz1 * rz2 * d / (square(rz1 * rx2 - rz2 * rx1) + square(rz1 * ry2 - rz2 * ry1));
  pos_u[2] = -2 * rz1 * rz2 * d / sqrt(square(rz1 * rx2 - rz2 * rx1) + square(rz1 * ry2 - rz2 * ry1));
//  theta_u = 0.5 * (atan2(ry1, rx1) - atan2(-pos_u[1], d - pos_u[0]) + atan2(ry2, rx2) - atan2(-pos_u[1], -d - pos_u[0]));
  
  Inc_Vec1_abs_perp[0] = d - pos_u[0];
  Inc_Vec1_abs_perp[1] = - pos_u[1];
  Inc_Vec1_abs_perp[2] = 0;
  Inc_Vec2_abs_perp[0] = -d - pos_u[0];
  Inc_Vec2_abs_perp[1] = - pos_u[1];
  Inc_Vec2_abs_perp[2] = 0;

  Normalize(Inc_Vec1_abs_perp);
  Normalize(Inc_Vec2_abs_perp);

  rx1_abs = Inc_Vec1_abs_perp[0];
  ry1_abs = Inc_Vec1_abs_perp[1];
  rx2_abs = Inc_Vec2_abs_perp[0];
  ry2_abs = Inc_Vec2_abs_perp[1];

  Inc_Vec1_perp[0] = Inc_Vec1[0];
  Inc_Vec1_perp[1] = Inc_Vec1[1];
  Inc_Vec1_perp[2] = 0;
  Inc_Vec2_perp[0] = Inc_Vec2[0];
  Inc_Vec2_perp[1] = Inc_Vec2[1];
  Inc_Vec2_perp[2] = 0;

//  Normalize(Inc_Vec1_perp);
//  Normalize(Inc_Vec2_perp);

  rx1 = Inc_Vec1_perp[0];
  ry1 = Inc_Vec1_perp[1];
  rx2 = Inc_Vec2_perp[0];
  ry2 = Inc_Vec2_perp[1];


  theta_u = atan2(rx1_abs * ry1 - ry1_abs * rx1 + rx2_abs * ry2 - ry2_abs * rx2, rx1 * rx1_abs + ry1 * ry1_abs + rx2 * rx2_abs + ry2 * ry2_abs);
 // theta_u = atan2(rx1_abs * ry1 - ry1_abs * rx1 , rx1 * rx1_abs + ry1 * ry1_abs );
}
