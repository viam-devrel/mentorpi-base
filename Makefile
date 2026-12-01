BIN := bin/mentorpi

.PHONY: test build module.tar.gz clean

test:
	go test -race ./...

build:
	CGO_ENABLED=0 GOOS=linux GOARCH=arm64 go build -tags no_cgo -ldflags="-s -w" -o $(BIN) .

module.tar.gz: build
	tar czf module.tar.gz meta.json $(BIN)

clean:
	rm -rf bin module.tar.gz
