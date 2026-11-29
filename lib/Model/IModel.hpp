#pragma once

#include "Data.hpp"

// ── Интерфейс навигационной модели ───────────────────────────

struct IModel {
    virtual ~IModel() = default;

    virtual DeltaS update(const IMUData& imu, float yaw) = 0;
    virtual void   onSpeed(const SpeedData& speed) = 0;
    virtual void   onGPS(const GPSData& gps) = 0;
    virtual void   onDelta(const DeltaS& /*delta*/) {}
};

// ── Композитная модель (дублирует события в две модели) ───────

struct CompositeModel : IModel {
    IModel* primary   = nullptr;
    IModel* secondary = nullptr;

    CompositeModel(IModel* prim, IModel* sec)
        : primary(prim), secondary(sec) {}

    DeltaS update(const IMUData& imu, float yaw) override
    {
        if (secondary) secondary->update(imu, yaw);
        DeltaS ds = primary ? primary->update(imu, yaw) : DeltaS {};
        if (secondary) secondary->onDelta(ds);
        return ds;
    }

    void onSpeed(const SpeedData& speed) override
    {
        if (primary)   primary->onSpeed(speed);
        if (secondary) secondary->onSpeed(speed);
    }

    void onGPS(const GPSData& gps) override
    {
        if (primary)   primary->onGPS(gps);
        if (secondary) secondary->onGPS(gps);
    }
};
