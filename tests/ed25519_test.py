"""Ed25519 against the RFC 8032 test vectors.  usage: python tests/ed25519_test.py"""
import os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'app'))
import ed25519 as E                                            # noqa: E402

SK1 = bytes.fromhex('9d61b19deffd5a60ba844af492ec2cc44449c5697b326919703bac031cae7f60')
PK1 = bytes.fromhex('d75a980182b10ab7d54bfed3c964073a0ee172f3daa62325af021a68f707511a')
SIG1 = bytes.fromhex('e5564300c360ac729086e2cc806e828a84877f1eb8e5d974d873e065224901555fb8821590a33bacc61e39701cf9b46bd25bf5f0595bbe24655141438e7a100b')


def test_rfc_vector_1():
    assert E.publickey(SK1) == PK1
    assert E.sign(SK1, b'') == SIG1
    assert E.verify(PK1, b'', SIG1)


def test_rfc_vector_2():
    sk = bytes.fromhex('4ccd089b28ff96da9db6c346ec114e0f5b8a319f35aba624da8cf6ed4fb8a6fb')
    assert E.publickey(sk).hex() == '3d4017c3e843895a92b70aa74d1b7ebc9c982ccf2ec4968cc0cd55f12af4660c'
    sig = E.sign(sk, b'\x72')
    assert sig.hex() == ('92a009a9f0d4cab8720e820b5f642540a2b27b5416503f8fb3762223ebdb69da'
                         '085ac1e43e15996e458f3613d0f11d8c387b2eaeb4302aeeb00d291612bb0c00')
    assert E.verify(E.publickey(sk), b'\x72', sig)


def test_rejects_tampering():
    assert not E.verify(PK1, b'x', SIG1)
    assert not E.verify(PK1, b'', SIG1[:-1] + bytes([SIG1[-1] ^ 1]))
    assert not E.verify(PK1, b'', b'short')
    assert not E.verify(b'bad key', b'', SIG1)


if __name__ == '__main__':
    for n, f in list(globals().items()):
        if n.startswith('test_'): f(); print('ok', n)
    print('ALL PASS')
