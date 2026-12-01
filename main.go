// Command mentorpi is a Viam module for the Hiwonder MentorPi (M1 mecanum, A1 Ackermann).
package main

import (
	"go.viam.com/rdk/components/base"
	"go.viam.com/rdk/components/camera"
	"go.viam.com/rdk/components/movementsensor"
	"go.viam.com/rdk/components/powersensor"
	"go.viam.com/rdk/components/servo"
	"go.viam.com/rdk/module"
	"go.viam.com/rdk/resource"
)

var models = []resource.APIModel{
	{API: base.API, Model: BaseModel},
	{API: movementsensor.API, Model: IMUModel},
	{API: powersensor.API, Model: BatteryModel},
	{API: movementsensor.API, Model: OdometryModel},
	{API: camera.API, Model: LidarModel},
	{API: servo.API, Model: ServoModel},
	{API: camera.API, Model: DepthCameraModel},
}

func main() { module.ModularMain(models...) }
