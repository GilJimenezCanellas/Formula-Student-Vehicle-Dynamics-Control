#include "../../include/modules/IdealBraking.h"
#include "../../include/TorqueVectoring.h"
#include <algorithm>
#include <cmath>

IdealBraking::IdealBraking(TorqueVectoring* tv_ptr, ros::NodeHandle& nh) : tv(tv_ptr)
{
    nh.param<double>("/CTRL/vhcl/COG_z", h_cog, 0.287);
    nh.param<double>("/CTRL/vhcl/g", g, 9.81);
    nh.param<double>("/CTRL/vhcl/AC", ac, 0.000491);
    nh.param<double>("/CTRL/vhcl/nf", nf, 8.0);
    nh.param<double>("/CTRL/vhcl/nr", nr, 4.0);
    nh.param<double>("/CTRL/vhcl/mud", mud, 0.45);
    nh.param<double>("/CTRL/vhcl/rm", rm, 0.0779);
    nh.param<double>("/CTRL/safety/BrakeThMax", brake_max, 0.7);
}

void IdealBraking::computeIdealCurveRegen()
{
    if (tv->enable_rb)
    {
        if (tv->awd)
        {
            double ax_hy_actual = computeHydDecc();
            double ax_el_target = tv->Fx_ref / tv->m;
            ax_total_target = ax_el_target + ax_hy_actual;
            Fx_total_f = computeIdealForceFront();
            Fx_el_f = std::max(Fx_total_f - Fx_hy_actual_f, tv->Fx_v_min / 2);
            if (Fx_el_f == tv->Fx_v_min / 2)
                ax_total_target = computeIdealDecc(Fx_hy_actual_f + Fx_el_f);

            Fx_el_r = std::max(ax_total_target * tv->m - Fx_el_f - Fx_hy_actual_f - Fx_hy_actual_r, tv->Fx_v_min / 2);
            tv->Trq_m_ref[0] = tv->Trq_m_ref[1] = Fx_el_f * tv->r / (tv->i * 2);
            tv->Trq_m_ref[2] = tv->Trq_m_ref[3] = Fx_el_r * tv->r / (tv->i * 2);
        }
        else
        {
            if (tv->command > -brake_max)
                Fx_el_r = tv->Fx_ref / 2;
            else
            {
                double ax_hy_actual = computeHydDecc();
                ax_total_target = computeIdealDecc(Fx_hy_actual_f);
                double Fx_el_at_start_hy = tv->Fx_v_min * brake_max / 2;
                double Fx_el_ideal = (ax_total_target * tv->m - Fx_hy_actual_f - Fx_hy_actual_r) / 2;
                Fx_el_r = std::min(std::max(Fx_el_ideal, std::min(Fx_el_at_start_hy, tv->Fx_ref / 2)), tv->Fx_ref / 2);
            }

            tv->Trq_m_ref[0] = tv->Trq_m_ref[1] = 0.0;
            tv->Trq_m_ref[2] = tv->Trq_m_ref[3] = Fx_el_r * tv->r / (tv->i * 2);
        }
    }
    else
        tv->Trq_m_ref[0] = tv->Trq_m_ref[1] = tv->Trq_m_ref[2] = tv->Trq_m_ref[3] = 0.0;
}

void IdealBraking::computeIdealCurveBrakeVectoring()
{
    // double Fx_hy_actual = computeHydDecc();
    // tv->Fx_ref = tv->Fx_ref + Fx_hy_actual;

    // tv->Mz_limit = tv->Mz_max / (tv->Fx_v_max_regen + Fx_hy_actual) * (tv->Fx_v_max_regen + Fx_hy_actual + tv->Fx_ref);

    // tv->Mz_ref_sat = (tv->Mz_ref > 0) ? min(tv->Mz_ref, tv->Mz_limit) : max(tv->Mz_ref, -tv->Mz_limit);
    // tv->anti_windup_mz +=
    //     (tv->Mz_ref_sat > 0) ? (tv->Mz_ref_sat - tv->Mz_limit) * tv->ts : (tv->Mz_ref_sat + tv->Mz_limit) * tv->ts;

    // // Torque allocator
    // tv->Trq_r = tv->r * (tv->Fx_ref + tv->Mz_ref_sat * (2 / tv->t)) / 2;
    // tv->Trq_l = tv->r * (tv->Fx_ref - tv->Mz_ref_sat * (2 / tv->t)) / 2;

    // if (tv->awd)
    // {
    //     double Fx_left, Fx_right, Fx_left_f, Fx_right_f, Fx_el_left_f, Fx_el_right_f, Fx_el_left_r, Fx_el_right_r;

    //     Fx_left = tv->Trq_l / tv->r;
    //     Fx_right = tv->Trq_r / tv->r;

    //     Fx_left_f = Fx_left * (tv->Fz_w_actual[0] / tv->Fz_left);
    //     Fx_right_f = Fx_right * (tv->Fz_w_actual[1] / tv->Fz_right);

    //     Fx_el_left_f = Fx_left_f - Fx_hy_actual_f / 2;
    //     Fx_el_right_f = Fx_right_f - Fx_hy_actual_r / 2;

    //     // if (Fx_el_left_f > Fx_w_max_regen) // cas on surt mes torque del que pots donar, recalcular Fx_left

    //     // if (Fx_el_right_f > Fx_w_max_regen) // recalcular Fx_right

    //     Fx_el_left_r = Fx_left - Fx_left_f - (Fx_hy_actual_f + Fx_hy_actual_r) / 2;
    //     Fx_el_right_r = Fx_right - Fx_right_f - (Fx_hy_actual_f + Fx_hy_actual_r) / 2;

    //     tv->Trq_m_ref[0] = Fx_el_left_f * tv->r / tv->i;
    //     tv->Trq_m_ref[1] = Fx_el_right_f * tv->r / tv->i;
    //     tv->Trq_m_ref[2] = Fx_el_left_r * tv->r / tv->i;
    //     tv->Trq_m_ref[3] = Fx_el_right_r * tv->r / tv->i;
    // }
}

double IdealBraking::computeHydDecc()
{
    double F_brakes_f = (ac * nf * mud) * tv->pressure_f;
    double F_brakes_r = (ac * nr * mud) * tv->pressure_r;
    Fx_hy_actual_f = -(rm / tv->r) * F_brakes_f;
    Fx_hy_actual_r = -(rm / tv->r) * F_brakes_r;
    return (Fx_hy_actual_f + Fx_hy_actual_r) / tv->m;
}

double IdealBraking::computeIdealForceFront()
{
    // different sign if we consider ax positive or negative when braking
    return ax_total_target * tv->m * (tv->lr - h_cog * ax_total_target / g) / (tv->lr + tv->lf);
}

double IdealBraking::computeIdealDecc(double Fx_front)
{
    // Considering negative Fx for braking, change sign of input and output
    return -((-tv->lr * g / (2.0 * h_cog)) +
           std::sqrt(std::pow(tv->lr * g / (2.0 * h_cog), 2) + ((tv->lf + tv->lr) * g / (tv->m * h_cog)) * -Fx_front));
}