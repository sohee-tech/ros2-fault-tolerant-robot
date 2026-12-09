"""Local HTTPS for the LAN monitor: phones allow service workers and push only on https (or localhost).

A small certificate authority is created once on this PC. The phone installs its certificate (/ca.crt) once and
then trusts the server certificate, which is re-issued for the current LAN addresses whenever they change.
The CA is name-constrained to private IPv4 ranges and 'localhost', so even a leaked CA key cannot impersonate
public web sites. Keys stay in ~/capstone_fault_ws/.webpush/tls (mode 600, git-ignored).
Remove the CA from the phone after the demo (README).
"""
import datetime
import ipaddress
import os

from cryptography import x509
from cryptography.hazmat.primitives import hashes, serialization
from cryptography.hazmat.primitives.asymmetric import ec
from cryptography.x509.oid import ExtendedKeyUsageOID, NameOID

PRIVATE_NETS = ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16', '127.0.0.0/8')
CA_NAME = 'AMR Monitor Local CA (capstone demo)'
LEAF_DAYS = 397                 # browsers reject longer server certificates
CA_DAYS = 3650


def _write(path, data, mode=0o600):
    tmp = path + '.tmp'
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, mode)
    with os.fdopen(fd, 'wb') as fp:
        fp.write(data)
    os.replace(tmp, path)


def _pem_key(key):
    return key.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                             serialization.NoEncryption())


def _now():
    return datetime.datetime.utcnow().replace(microsecond=0)


def servable(ip):
    """Only private addresses get a certificate (the CA could not sign others anyway)."""
    try:
        addr = ipaddress.ip_address(ip)
    except ValueError:
        return False
    return addr.version == 4 and any(addr in ipaddress.ip_network(n) for n in PRIVATE_NETS)


class LocalTLS:
    def __init__(self, directory):
        self.dir = os.path.expanduser(directory)
        self.ca_cert_path = os.path.join(self.dir, 'ca.crt')
        self.ca_key_path = os.path.join(self.dir, 'ca.key')
        self.cert_path = os.path.join(self.dir, 'server.crt')
        self.key_path = os.path.join(self.dir, 'server.key')
        self.ips = ()

    def ensure_ca(self):
        if os.path.exists(self.ca_cert_path) and os.path.exists(self.ca_key_path):
            with open(self.ca_key_path, 'rb') as fp:
                self.ca_key = serialization.load_pem_private_key(fp.read(), password=None)
            with open(self.ca_cert_path, 'rb') as fp:
                self.ca_cert = x509.load_pem_x509_certificate(fp.read())
            return
        os.makedirs(self.dir, mode=0o700, exist_ok=True)
        key = ec.generate_private_key(ec.SECP256R1())
        name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, CA_NAME)])
        constraints = x509.NameConstraints(
            permitted_subtrees=[x509.IPAddress(ipaddress.ip_network(n)) for n in PRIVATE_NETS]
            + [x509.DNSName('localhost')], excluded_subtrees=None)
        cert = (x509.CertificateBuilder().subject_name(name).issuer_name(name).public_key(key.public_key())
                .serial_number(x509.random_serial_number())
                .not_valid_before(_now() - datetime.timedelta(days=1))
                .not_valid_after(_now() + datetime.timedelta(days=CA_DAYS))
                .add_extension(x509.BasicConstraints(ca=True, path_length=0), critical=True)
                .add_extension(x509.KeyUsage(digital_signature=True, content_commitment=False, key_encipherment=False,
                                             data_encipherment=False, key_agreement=False, key_cert_sign=True,
                                             crl_sign=True, encipher_only=False, decipher_only=False), critical=True)
                .add_extension(constraints, critical=True)
                .add_extension(x509.SubjectKeyIdentifier.from_public_key(key.public_key()), critical=False)
                .sign(key, hashes.SHA256()))
        _write(self.ca_key_path, _pem_key(key))
        _write(self.ca_cert_path, cert.public_bytes(serialization.Encoding.PEM), 0o644)
        self.ca_key, self.ca_cert = key, cert

    def ca_der(self):
        return self.ca_cert.public_bytes(serialization.Encoding.DER)

    def fingerprint(self):
        return self.ca_cert.fingerprint(hashes.SHA256()).hex(':').upper()

    def issue(self, ips):
        """(Re)issue the server certificate for these addresses + localhost. Returns True when files changed."""
        ips = tuple(sorted({ip for ip in ips if servable(ip)} | {'127.0.0.1'}))
        if ips == self.ips and os.path.exists(self.cert_path):
            return False
        key = ec.generate_private_key(ec.SECP256R1())
        san = [x509.DNSName('localhost')] + [x509.IPAddress(ipaddress.ip_address(ip)) for ip in ips]
        cert = (x509.CertificateBuilder()
                .subject_name(x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, 'AMR monitor')]))
                .issuer_name(self.ca_cert.subject).public_key(key.public_key())
                .serial_number(x509.random_serial_number())
                .not_valid_before(_now() - datetime.timedelta(days=1))
                .not_valid_after(_now() + datetime.timedelta(days=LEAF_DAYS))
                .add_extension(x509.SubjectAlternativeName(san), critical=False)
                .add_extension(x509.BasicConstraints(ca=False, path_length=None), critical=True)
                .add_extension(x509.ExtendedKeyUsage([ExtendedKeyUsageOID.SERVER_AUTH]), critical=False)
                .add_extension(x509.AuthorityKeyIdentifier.from_issuer_public_key(self.ca_key.public_key()),
                               critical=False)
                .sign(self.ca_key, hashes.SHA256()))
        _write(self.key_path, _pem_key(key))
        _write(self.cert_path, cert.public_bytes(serialization.Encoding.PEM)
               + self.ca_cert.public_bytes(serialization.Encoding.PEM), 0o644)
        self.ips = ips
        return True
