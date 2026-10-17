#include "vector2F.h"
#include <math.h>

Vector2F::Vector2F(){
    x = 0;
    y = 0;
}

Vector2F::Vector2F(float x, float y){
    this->x = x;
    this->y = y;
}

Vector2F Vector2F::rotate(float theta){
    float newX = x*cos(theta) - y * sin(theta);
    y = x * sin(theta) + y * cos(theta);
    x = newX;
    return *this;
}