/*
    Integer PI controller HEADER file

    Created on: Jan 31, 2023

    Author: Coskun ERGAN
*/

#ifndef __PI_CONTROLLER_H
#define __PI_CONTROLLER_H

#define PI_MULT   4096

class pi_controller
{
public:
    pi_controller(const int &kp, const int &ki, const int &limit_min, const int &limit_max)
        : mkp(kp),
          mki(ki),
          mlimit_min(limit_min),
          mlimit_max(limit_max) {} const
    void clear()
    {
        integrator = 0;
        prev_error = 0;
        out = 0;
    }
    int &update(const int &set, const int &measure)
    {
        int max_temp;
        int min_temp;
        int error = set - measure;
        int proportional;

        error *= PI_MULT;
        proportional = error / mkp;
        integrator += (error + prev_error) / mki;
        //---------------
        if((mlimit_max * PI_MULT) > proportional)
        {
            max_temp = (mlimit_max * PI_MULT) - proportional;
        }
        else
        {
            max_temp = 0;
        }
        //---------------
        if((mlimit_min * PI_MULT) < proportional)
        {
            min_temp = (mlimit_min * PI_MULT) - proportional;
        }
        else
        {
            min_temp = 0;
        }
        //---------------
        if(integrator > max_temp)
        {
            integrator = max_temp;
        }
        else if(integrator < min_temp)
        {
            integrator = min_temp;
        }
        //---------------
        out = proportional + integrator;
        //---------------
        if(out > (mlimit_max * PI_MULT))
        {
            out = (mlimit_max * PI_MULT);
        }
        else if(out < (mlimit_min * PI_MULT))
        {
            out = (mlimit_min * PI_MULT);
        }
        //---------------
        prev_error = error;
        out /= PI_MULT;
        return out;
    }
private:
    const int mkp;
    const int mki;
    const int mlimit_min;
    const int mlimit_max;
    int integrator;
    int prev_error;
    int out;
};

#endif //__PI_CONTROLLER_H