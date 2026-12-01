package main

import (
	"testing"

	"go.viam.com/rdk/resource"
)

func TestAllModelsRegistered(t *testing.T) {
	inMain := map[resource.APIModel]bool{}
	for _, m := range models {
		inMain[m] = true
		if _, ok := resource.LookupRegistration(m.API, m.Model); !ok {
			t.Errorf("%s %s not registered", m.API, m.Model)
		}
	}
	for k := range resource.RegisteredResources() {
		if k.Model.Family == family && !inMain[k] {
			t.Errorf("%s %s registered but missing from models", k.API, k.Model)
		}
	}
}
