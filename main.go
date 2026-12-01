// Command mentorpi is a Viam module for the Hiwonder MentorPi (M1 mecanum, A1 Ackermann).
package main

import (
	"go.viam.com/rdk/components/base"
	"go.viam.com/rdk/components/movementsensor"
	"go.viam.com/rdk/components/powersensor"
	"go.viam.com/rdk/module"
	"go.viam.com/rdk/resource"
)

func main() {
	module.ModularMain(
		resource.APIModel{API: base.API, Model: BaseModel},
		resource.APIModel{API: movementsensor.API, Model: IMUModel},
		resource.APIModel{API: powersensor.API, Model: BatteryModel},
	)
}
