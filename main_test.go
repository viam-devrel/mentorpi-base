package main

import (
	"testing"

	"go.viam.com/rdk/resource"
)

func TestAllModelsRegistered(t *testing.T) {
	if len(models) != 5 {
		t.Fatalf("%d models in main, want 5", len(models))
	}
	for _, m := range models {
		if _, ok := resource.LookupRegistration(m.API, m.Model); !ok {
			t.Errorf("%s %s not registered", m.API, m.Model)
		}
	}
}
